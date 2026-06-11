#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <arduinoFFT.h>
#include <math.h>
#include <string.h>

// FreeRTOS headers
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/ringbuf.h"

// =======================================================
// PIN CONFIG
// =======================================================
#define I2C_SDA 8
#define I2C_SCL 9

// =======================================================
// AUDIO CONFIG
// =======================================================
#define SAMPLING_FREQUENCY 22050
#define SAMPLES 512
#define NUM_BANDS 16

// Ring buffer untuk data PCM dari audio_streamer.py
#define RING_BUFFER_SIZE_1 (64 * 1024)
#define RING_BUFFER_SIZE_2 (32 * 1024)
#define RING_BUFFER_SIZE_3 (16 * 1024)

// Deadline FFT untuk analisis RTOS
#define FFT_DEADLINE_US 30000

// =======================================================
// OLED CONFIG
// =======================================================
// PENTING:
// OLED kamu berhasil pakai SOFTWARE I2C, jadi jangan pakai HW_I2C.
// Urutan SW_I2C U8g2: rotation, clock/SCL, data/SDA, reset.
U8G2_SSD1306_128X64_NONAME_F_SW_I2C u8g2(
  U8G2_R0,
  I2C_SCL,
  I2C_SDA,
  U8X8_PIN_NONE
);

// Kalau suatu saat display blank lagi dan ternyata OLED-nya SH1106,
// ganti constructor di atas menjadi:
//
// U8G2_SH1106_128X64_NONAME_F_SW_I2C u8g2(
//   U8G2_R0,
//   I2C_SCL,
//   I2C_SDA,
//   U8X8_PIN_NONE
// );

// =======================================================
// RTOS OBJECTS
// =======================================================
RingbufHandle_t audioRingBuffer = NULL;
QueueHandle_t spectrumQueue = NULL;
SemaphoreHandle_t xStatsMutex = NULL;

TaskHandle_t hAudioTask = NULL;
TaskHandle_t hDSPTask = NULL;
TaskHandle_t hDisplayTask = NULL;
TaskHandle_t hMonitorTask = NULL;

// =======================================================
// DATA STRUCT
// =======================================================
typedef struct {
  uint8_t bars[NUM_BANDS];
  uint32_t frameId;
  uint32_t fftTimeUs;
  uint32_t deadlineMiss;
  float dominantFreq;
} SpectrumFrame;

// =======================================================
// DSP BUFFERS
// Dibuat global/static supaya tidak membebani stack task
// =======================================================
static int16_t audio_samples[SAMPLES];
static double vReal[SAMPLES];
static double vImag[SAMPLES];

// =======================================================
// GLOBAL STATS
// =======================================================
uint32_t gBytesReceived = 0;
uint32_t gRingBufferOverflow = 0;
uint32_t gFFTFrames = 0;
uint32_t gDisplayFrames = 0;
uint32_t gDeadlineMiss = 0;
uint32_t gLastFFTTimeUs = 0;
uint32_t gRingBufferSizeUsed = 0;
float gLastDominantFreq = 0.0;

// =======================================================
// FUNCTION DECLARATIONS
// =======================================================
void AudioAcquisitionTask(void *pvParameters);
void DSPTask(void *pvParameters);
void OLEDDisplayTask(void *pvParameters);
void MonitorTask(void *pvParameters);

void scanI2C();
void initOLED();
void drawStartupScreen();
void drawWaitingScreen();
void drawSpectrum(const SpectrumFrame &spectrum);

// =======================================================
// SETUP
// =======================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(5);
  delay(1500);

  Serial.println();
  Serial.println("=== ESP32-S3 FreeRTOS MP3/PCM Spectrum Visualizer ===");

  // Cek PSRAM, tapi sistem tetap jalan walaupun PSRAM tidak ada.
  if (psramInit()) {
    Serial.printf("PSRAM terdeteksi. Total: %lu bytes, Free: %lu bytes\n",
                  (unsigned long)ESP.getPsramSize(),
                  (unsigned long)ESP.getFreePsram());
  } else {
    Serial.println("PSRAM TIDAK TERDETEKSI. Sistem menggunakan Internal SRAM.");
  }

  // Hardware I2C hanya untuk scanner.
  // OLED display-nya sendiri pakai SW_I2C.
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  scanI2C();

  // OLED init
  initOLED();
  drawStartupScreen();

  // Buat ring buffer audio
  audioRingBuffer = xRingbufferCreate(RING_BUFFER_SIZE_1, RINGBUF_TYPE_BYTEBUF);
  gRingBufferSizeUsed = RING_BUFFER_SIZE_1;

  if (audioRingBuffer == NULL) {
    audioRingBuffer = xRingbufferCreate(RING_BUFFER_SIZE_2, RINGBUF_TYPE_BYTEBUF);
    gRingBufferSizeUsed = RING_BUFFER_SIZE_2;
  }

  if (audioRingBuffer == NULL) {
    audioRingBuffer = xRingbufferCreate(RING_BUFFER_SIZE_3, RINGBUF_TYPE_BYTEBUF);
    gRingBufferSizeUsed = RING_BUFFER_SIZE_3;
  }

  if (audioRingBuffer == NULL) {
    Serial.println("FATAL: Gagal membuat audio ring buffer.");

    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tr);
    u8g2.drawStr(0, 12, "FATAL ERROR");
    u8g2.drawStr(0, 28, "RingBuffer fail");
    u8g2.sendBuffer();

    while (true) {
      delay(1000);
    }
  }

  Serial.printf("Ring Buffer berhasil dibuat: %lu bytes\n",
                (unsigned long)gRingBufferSizeUsed);

  // Queue hasil FFT ke OLED task
  spectrumQueue = xQueueCreate(4, sizeof(SpectrumFrame));
  if (spectrumQueue == NULL) {
    Serial.println("FATAL: Gagal membuat spectrumQueue.");
    while (true) {
      delay(1000);
    }
  }

  // Mutex statistik
  xStatsMutex = xSemaphoreCreateMutex();
  if (xStatsMutex == NULL) {
    Serial.println("FATAL: Gagal membuat xStatsMutex.");
    while (true) {
      delay(1000);
    }
  }

  // =======================================================
  // TASK CREATION
  // =======================================================

  // Task 1: Baca data PCM dari USB Serial
  xTaskCreatePinnedToCore(
    AudioAcquisitionTask,
    "AudioAcqTask",
    4096,
    NULL,
    10,
    &hAudioTask,
    0
  );

  // Task 2: FFT / DSP
  xTaskCreatePinnedToCore(
    DSPTask,
    "DSP_FFT_Task",
    8192,
    NULL,
    6,
    &hDSPTask,
    1
  );

  // Task 3: OLED Display
  xTaskCreatePinnedToCore(
    OLEDDisplayTask,
    "OLED_Task",
    8192,
    NULL,
    3,
    &hDisplayTask,
    1
  );

  // Task 4: Monitor RTOS
  xTaskCreatePinnedToCore(
    MonitorTask,
    "MonitorTask",
    4096,
    NULL,
    1,
    &hMonitorTask,
    1
  );

  Serial.println("Semua task FreeRTOS telah dijadwalkan.");
  Serial.println("Jalankan audio_streamer.py untuk mulai mengirim MP3 sebagai PCM.");
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}

// =======================================================
// I2C SCANNER
// =======================================================
void scanI2C() {
  Serial.println("Memulai pemindaian I2C...");

  int nDevices = 0;

  for (byte address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    byte error = Wire.endTransmission();

    if (error == 0) {
      Serial.printf("Device I2C ditemukan pada alamat: 0x%02X\n", address);
      nDevices++;
    }
  }

  if (nDevices == 0) {
    Serial.println("PERINGATAN: Tidak ada device I2C ditemukan.");
    Serial.println("Cek VCC, GND, SDA, SCL, dan pin GPIO8/GPIO9.");
  } else {
    Serial.println("Scan I2C selesai.");
  }
}

// =======================================================
// OLED FUNCTIONS
// =======================================================
void initOLED() {
  Serial.println("OLED init start...");

  // OLED kamu terdeteksi 0x3C.
  // Di U8g2, alamat 0x3C ditulis sebagai 0x78.
  u8g2.setI2CAddress(0x78);

  u8g2.begin();

  Serial.println("OLED init done.");
}

void drawStartupScreen() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tr);

  u8g2.drawStr(0, 10, "RTOS MP3 SPECTRUM");
  u8g2.drawStr(0, 24, "ESP32-S3 + OLED");
  u8g2.drawStr(0, 38, "Input: USB PCM");
  u8g2.drawStr(0, 52, "Waiting audio...");

  u8g2.sendBuffer();
}

void drawWaitingScreen() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tr);

  u8g2.drawStr(0, 10, "RTOS SPECTRUM");
  u8g2.drawHLine(0, 12, 128);
  u8g2.drawStr(0, 30, "Waiting PCM...");
  u8g2.drawStr(0, 44, "Run streamer.py");

  u8g2.sendBuffer();
}

void drawSpectrum(const SpectrumFrame &spectrum) {
  u8g2.clearBuffer();

  // Header
  u8g2.setFont(u8g2_font_5x7_tr);

  u8g2.drawStr(0, 8, "PLAY");

  char freqText[20];
  snprintf(freqText, sizeof(freqText), "%dHz", (int)spectrum.dominantFreq);
  u8g2.drawStr(35, 8, freqText);

  char missText[20];
  snprintf(missText, sizeof(missText), "M:%lu", (unsigned long)spectrum.deadlineMiss);
  u8g2.drawStr(92, 8, missText);

  u8g2.drawHLine(0, 10, 128);

  // 16 band spectrum
  // Setiap band: area 8 px, bar 6 px + gap 2 px
  for (int i = 0; i < NUM_BANDS; i++) {
    int x = i * 8 + 1;
    int h = spectrum.bars[i];

    if (h > 52) h = 52;
    if (h < 0) h = 0;

    int y = 63 - h;

    if (h > 0) {
      u8g2.drawBox(x, y, 6, h);
    }
  }

  u8g2.sendBuffer();
}

// =======================================================
// TASK 1: AUDIO ACQUISITION
// Menerima PCM 16-bit mono dari audio_streamer.py melalui Serial
// =======================================================
void AudioAcquisitionTask(void *pvParameters) {
  uint8_t rx_temp[512];

  while (true) {
    int available = Serial.available();

    if (available > 0) {
      int to_read = min(available, (int)sizeof(rx_temp));
      int read_bytes = Serial.readBytes(rx_temp, to_read);

      if (read_bytes > 0) {
        BaseType_t res = xRingbufferSend(
          audioRingBuffer,
          rx_temp,
          read_bytes,
          pdMS_TO_TICKS(5)
        );

        if (xSemaphoreTake(xStatsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
          if (res == pdTRUE) {
            gBytesReceived += read_bytes;
          } else {
            gRingBufferOverflow++;
          }
          xSemaphoreGive(xStatsMutex);
        }
      }
    } else {
      vTaskDelay(pdMS_TO_TICKS(1));
    }
  }
}

// =======================================================
// TASK 2: DSP / FFT
// Membaca 512 sample PCM, melakukan FFT, mengirim hasil ke OLED task
// =======================================================
void DSPTask(void *pvParameters) {
  const size_t bytes_to_read = SAMPLES * sizeof(int16_t);

  arduinoFFT FFT = arduinoFFT(vReal, vImag, SAMPLES, SAMPLING_FREQUENCY);

  uint32_t frameCounter = 0;

  while (true) {
    size_t bytes_received = 0;
    uint8_t *p_dest = (uint8_t *)audio_samples;

    // Ambil data sampai terkumpul 1024 byte = 512 sample
    while (bytes_received < bytes_to_read) {
      size_t item_size = 0;

      void *item = xRingbufferReceiveUpTo(
        audioRingBuffer,
        &item_size,
        pdMS_TO_TICKS(50),
        bytes_to_read - bytes_received
      );

      if (item != NULL) {
        memcpy(p_dest + bytes_received, item, item_size);
        bytes_received += item_size;
        vRingbufferReturnItem(audioRingBuffer, item);
      } else {
        vTaskDelay(pdMS_TO_TICKS(2));
      }
    }

    uint32_t startUs = micros();

    // Hitung DC offset
    double mean = 0.0;
    for (int i = 0; i < SAMPLES; i++) {
      mean += (double)audio_samples[i];
    }
    mean /= SAMPLES;

    // Masukkan ke buffer FFT
    for (int i = 0; i < SAMPLES; i++) {
      vReal[i] = (double)audio_samples[i] - mean;
      vImag[i] = 0.0;
    }

    // FFT
    FFT.Windowing(FFT_WIN_TYP_HAMMING, FFT_FORWARD);
    FFT.Compute(FFT_FORWARD);
    FFT.ComplexToMagnitude();

    SpectrumFrame out;
    memset(&out, 0, sizeof(out));

    out.frameId = frameCounter++;

    // Cari frekuensi dominan
    double maxMag = 0.0;
    int maxIndex = 1;

    for (int i = 1; i < SAMPLES / 2; i++) {
      if (vReal[i] > maxMag) {
        maxMag = vReal[i];
        maxIndex = i;
      }
    }

    out.dominantFreq = ((float)maxIndex * (float)SAMPLING_FREQUENCY) / (float)SAMPLES;

    // Mapping FFT bin ke 16 band
    int bins_per_band = (SAMPLES / 2) / NUM_BANDS;
    double bandValues[NUM_BANDS];

    double bandMax = 0.0;

    for (int band = 0; band < NUM_BANDS; band++) {
      double sum = 0.0;

      for (int b = 0; b < bins_per_band; b++) {
        int bin_idx = (band * bins_per_band) + b + 1;

        if (bin_idx < SAMPLES / 2) {
          sum += vReal[bin_idx];
        }
      }

      double avg = sum / bins_per_band;
      bandValues[band] = avg;

      if (avg > bandMax) {
        bandMax = avg;
      }
    }

    // Dynamic scaling supaya bar tetap kelihatan walau volume kecil
    if (bandMax < 1.0) {
      bandMax = 1.0;
    }

    for (int band = 0; band < NUM_BANDS; band++) {
      double normalized = bandValues[band] / bandMax;

      int hLinear = (int)(normalized * 48.0);
      int hLog = (int)(8.0 * log10(bandValues[band] + 1.0));

      int h = hLinear;
      if (hLog > h) h = hLog;

      if (h > 52) h = 52;
      if (h < 0) h = 0;

      out.bars[band] = (uint8_t)h;
    }

    uint32_t fftTime = micros() - startUs;
    out.fftTimeUs = fftTime;

    if (xSemaphoreTake(xStatsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      gFFTFrames++;
      gLastFFTTimeUs = fftTime;
      gLastDominantFreq = out.dominantFreq;

      if (fftTime > FFT_DEADLINE_US) {
        gDeadlineMiss++;
      }

      out.deadlineMiss = gDeadlineMiss;

      xSemaphoreGive(xStatsMutex);
    }

    // Kirim hasil ke OLED task
    // Kalau queue penuh, buang frame lama agar display tidak telat
    if (xQueueSend(spectrumQueue, &out, 0) != pdTRUE) {
      SpectrumFrame dummy;
      xQueueReceive(spectrumQueue, &dummy, 0);
      xQueueSend(spectrumQueue, &out, 0);
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// =======================================================
// TASK 3: OLED DISPLAY
// =======================================================
void OLEDDisplayTask(void *pvParameters) {
  SpectrumFrame spectrum;
  uint32_t lastFrameMs = 0;

  drawWaitingScreen();

  while (true) {
    if (xQueueReceive(spectrumQueue, &spectrum, pdMS_TO_TICKS(100)) == pdTRUE) {
      drawSpectrum(spectrum);

      if (xSemaphoreTake(xStatsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        gDisplayFrames++;
        xSemaphoreGive(xStatsMutex);
      }

      lastFrameMs = millis();
    } else {
      // Kalau tidak ada audio cukup lama, tampilkan waiting screen
      if (millis() - lastFrameMs > 1000) {
        drawWaitingScreen();
        lastFrameMs = millis();
      }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// =======================================================
// TASK 4: MONITOR
// Untuk serial log dan bahan laporan RTOS
// =======================================================
void MonitorTask(void *pvParameters) {
  while (true) {
    uint32_t bytesReceived;
    uint32_t overflow;
    uint32_t fftFrames;
    uint32_t displayFrames;
    uint32_t deadlineMiss;
    uint32_t lastFFT;
    float domFreq;

    if (xSemaphoreTake(xStatsMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      bytesReceived = gBytesReceived;
      overflow = gRingBufferOverflow;
      fftFrames = gFFTFrames;
      displayFrames = gDisplayFrames;
      deadlineMiss = gDeadlineMiss;
      lastFFT = gLastFFTTimeUs;
      domFreq = gLastDominantFreq;
      xSemaphoreGive(xStatsMutex);
    } else {
      bytesReceived = 0;
      overflow = 0;
      fftFrames = 0;
      displayFrames = 0;
      deadlineMiss = 0;
      lastFFT = 0;
      domFreq = 0;
    }

    Serial.println("===== RTOS MONITOR =====");
    Serial.printf("Bytes received      : %lu\n", (unsigned long)bytesReceived);
    Serial.printf("Ring overflow       : %lu\n", (unsigned long)overflow);
    Serial.printf("FFT frames          : %lu\n", (unsigned long)fftFrames);
    Serial.printf("Display frames      : %lu\n", (unsigned long)displayFrames);
    Serial.printf("Last FFT time       : %lu us\n", (unsigned long)lastFFT);
    Serial.printf("Deadline miss       : %lu\n", (unsigned long)deadlineMiss);
    Serial.printf("Dominant freq       : %d Hz\n", (int)domFreq);
    Serial.printf("Ring buffer size    : %lu bytes\n", (unsigned long)gRingBufferSizeUsed);
    Serial.printf("Free heap           : %lu bytes\n", (unsigned long)ESP.getFreeHeap());

    if (hAudioTask != NULL) {
      Serial.printf("Stack Audio HWM     : %lu words\n", (unsigned long)uxTaskGetStackHighWaterMark(hAudioTask));
    }

    if (hDSPTask != NULL) {
      Serial.printf("Stack DSP HWM       : %lu words\n", (unsigned long)uxTaskGetStackHighWaterMark(hDSPTask));
    }

    if (hDisplayTask != NULL) {
      Serial.printf("Stack OLED HWM      : %lu words\n", (unsigned long)uxTaskGetStackHighWaterMark(hDisplayTask));
    }

    Serial.println();

    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <driver/i2s_std.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <esp_rom_crc.h>
#include <math.h>

// ==========================================
// 1. KONFIGURASI PIN GPIO (ESP32-S3 N16R8)
// ==========================================
// LCD ST7789 (2.0" 240x320)
#define TFT_SCLK 12
#define TFT_MOSI 13
#define TFT_CS   10
#define TFT_DC   9
#define TFT_RST  8

// Rotary Encoder
#define ENC_CLK  16
#define ENC_DT   17
#define ENC_SW   18

// Audio I2S (PCM1808 ADC & Dual PCM1502/PCM5102 DAC)
#define I2S_BCLK 4
#define I2S_LRCK 5
#define I2S_MCLK 15  // 12.288 MHz (48kHz * 256)
#define I2S_DIN  7   // DOUT dari PCM1808 -> ESP32
#define I2S_DOUT1 6  // DIN ke PCM1502/PCM5102 #1 (OUT1 & OUT2)
#define I2S_DOUT2 21 // DIN ke PCM1502/PCM5102 #2 (OUT3 & OUT4)

// ==========================================
// 2. KONSTANTA AUDIO & DSP
// ==========================================
#define SAMPLE_RATE     48000
#define BLOCK_SIZE      64      // ~1.33 ms latency per blok
#define MAX_DELAY_MS    300.0f
#define MAX_DELAY_SAMP  ((int)(SAMPLE_RATE * MAX_DELAY_MS / 1000.0f) + 1)

// ==========================================
// 3. STRUKTUR DATA DSP & PRESET
// ==========================================
struct Biquad {
  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f, a1 = 0.0f, a2 = 0.0f;
  float z1 = 0.0f, z2 = 0.0f; // Direct Form II Transposed (DF2T)

  inline float process(float in) {
    float out = in * b0 + z1;
    z1 = in * b1 + z2 - a1 * out;
    z2 = in * b2 - a2 * out;
    return out;
  }

  void setIdentity() {
    b0 = 1.0f; b1 = b2 = a1 = a2 = z1 = z2 = 0.0f;
  }

  void setPeaking(float freq, float q, float gainDB) {
    float A = powf(10.0f, gainDB / 40.0f);
    float w0 = 2.0f * PI * freq / SAMPLE_RATE;
    float alpha = sinf(w0) / (2.0f * q);
    float cosw0 = cosf(w0);
    float a0 = 1.0f + alpha / A;
    b0 = (1.0f + alpha * A) / a0;
    b1 = (-2.0f * cosw0) / a0;
    b2 = (1.0f - alpha * A) / a0;
    a1 = b1;
    a2 = (1.0f - alpha / A) / a0;
  }

  void setLPF(float freq, float q) {
    float w0 = 2.0f * PI * freq / SAMPLE_RATE;
    float alpha = sinf(w0) / (2.0f * q);
    float cosw0 = cosf(w0);
    float a0 = 1.0f + alpha;
    b0 = ((1.0f - cosw0) / 2.0f) / a0;
    b1 = (1.0f - cosw0) / a0;
    b2 = b0;
    a1 = (-2.0f * cosw0) / a0;
    a2 = (1.0f - alpha) / a0;
  }

  void setHPF(float freq, float q) {
    float w0 = 2.0f * PI * freq / SAMPLE_RATE;
    float alpha = sinf(w0) / (2.0f * q);
    float cosw0 = cosf(w0);
    float a0 = 1.0f + alpha;
    b0 = ((1.0f + cosw0) / 2.0f) / a0;
    b1 = -(1.0f + cosw0) / a0;
    b2 = b0;
    a1 = (-2.0f * cosw0) / a0;
    a2 = (1.0f - alpha) / a0;
  }
};

struct InputParams {
  float gainDB = 0.0f;
  float gateThreshDB = -50.0f;
  float limiterThreshDB = 0.0f;
  float limiterRatio = 10.0f;
  float limiterAttackMs = 5.0f;
  float limiterReleaseMs = 100.0f;
  bool phaseInvert = false;
  bool mute = false;
  float peqFreq[9] = {32, 64, 125, 250, 500, 1000, 2000, 4000, 8000};
  float peqQ[9] = {1, 1, 1, 1, 1, 1, 1, 1, 1};
  float peqGain[9] = {0};
};

struct OutputParams {
  uint8_t routeSrc = 0;
  float gainDB = 0.0f;
  float delayMs = 0.0f;
  float hpfFreq = 20.0f;
  float lpfFreq = 20000.0f;
  uint8_t xoverType = 0; // 0: Linkwitz-Riley, 1: Butterworth, 2: Bessel
  uint8_t xoverSlope = 24;
  float peqFreq[9] = {32, 64, 125, 250, 500, 1000, 2000, 4000, 8000};
  float peqQ[9] = {1, 1, 1, 1, 1, 1, 1, 1, 1};
  float peqGain[9] = {0};
  float limThreshDB = 0.0f;
  float limiterRatio = 10.0f;
  float limiterAttackMs = 1.0f;
  float limiterReleaseMs = 100.0f;
  bool phaseInvert = false;
  bool mute = false;
};

struct SystemPreset {
  char name[16];
  uint8_t inputMode = 0; // 0: stereo, 1: B=A, 2: mono A+B
  float masterGainDB = 0.0f;
  bool linkInputAB = false;
  bool linkOut12 = false;
  bool linkOut34 = false;
  InputParams in[2];
  OutputParams out[4];
  uint32_t crc32;
};

// ==========================================
// 4. OBJEK HARDWARE & VARIABEL GLOBAL
// ==========================================
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);
i2s_chan_handle_t i2sRxChan = NULL;
i2s_chan_handle_t i2sTx1Chan = NULL;
i2s_chan_handle_t i2sTx2Chan = NULL;
WebServer server(80);
Preferences prefs;
SemaphoreHandle_t presetMutex = NULL;

SystemPreset currentPreset;
uint8_t activePresetIdx = 0; // 0..3 (P1..P4)

// DSP State Arrays
Biquad inPEQ[2][9];
Biquad outHPF[4][4];
Biquad outLPF[4][4];
Biquad outPEQ[4][9];

float delayBuffer[4][MAX_DELAY_SAMP];
int delayWriteIdx[4] = {0};
float limEnv[4] = {0.0f};
float limiterGain[4] = {1.0f, 1.0f, 1.0f, 1.0f};
float inputLimEnv[2] = {0.0f, 0.0f};
float inputLimiterGain[2] = {1.0f, 1.0f};
float inputGateGain[2] = {0.0f, 0.0f};
float outputGateGain[4] = {0.0f, 0.0f, 0.0f, 0.0f};
float rampGain = 0.0f; // Anti-pop smooth ramp (2.0 detik ON)

// Metering (untuk LCD & Web UI)
volatile float vuIn[2] = {-60.0f, -60.0f};
volatile float vuOut[4] = {-60.0f, -60.0f, -60.0f, -60.0f};
volatile float grOut[4] = {0.0f, 0.0f, 0.0f, 0.0f};

// Navigasi UI
volatile int encoderPos = 0;
volatile uint8_t encoderState = 0;
uint8_t uiScreen = 0;      // 0: VU Meter, 1: Main Menu, 2: GEQ, 3: X-Over, 4: Limiter
uint8_t selectedMenu = 0;
uint8_t activeOutCh = 0;   // 0..3 (OUT 1..OUT 4)
uint8_t activeInCh = 0;
uint8_t subParamIdx = 0;
unsigned long btnDownTime = 0;
bool btnHeld = false;
uint8_t copyTargetOut = 1;
bool copyConfirmArmed = false;

bool needSaveNVS = false;
bool webTaskRunning = false;
unsigned long lastEditTime = 0;

const float PEQ_DEFAULT_FREQS[9] = {32, 64, 125, 250, 500, 1000, 2000, 4000, 8000};
const uint16_t CH_COLORS[4] = {ST77XX_CYAN, ST77XX_GREEN, ST77XX_YELLOW, ST77XX_MAGENTA};

// ==========================================
// 5. FUNGSI DSP & UPDATE KOEFISIEN
// ==========================================
inline float dbToLinear(float db) {
  return powf(10.0f, db / 20.0f);
}

inline float linearToDb(float lin) {
  if (lin < 0.00001f) return -100.0f;
  return 20.0f * log10f(lin);
}

inline int32_t floatToPcm32(float sample) {
  if (sample >= 1.0f) return INT32_MAX;
  if (sample <= -1.0f) return INT32_MIN;
  return (int32_t)(sample * 2147483648.0f);
}

void updateAllDSPFilters() {
  if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
  for (int ch = 0; ch < 2; ch++) {
    for (int b = 0; b < 9; b++) {
      inPEQ[ch][b].setPeaking(currentPreset.in[ch].peqFreq[b], currentPreset.in[ch].peqQ[b], currentPreset.in[ch].peqGain[b]);
    }
  }

  for (int ch = 0; ch < 4; ch++) {
    OutputParams &out = currentPreset.out[ch];
    int sections = out.xoverSlope >= 48 ? 4 : (out.xoverSlope >= 24 ? 2 : 1);
    static const float butterworthQ[4] = {0.7071068f, 0.5411961f, 1.3065630f, 0.5097956f};
    static const float butterworthQ8[4] = {0.5097956f, 0.6013449f, 0.8999762f, 2.5629154f};
    static const float besselQ[4] = {0.5773503f, 0.5219346f, 0.8055383f, 1.2256694f};
    float q[4] = {0.7071068f, 0.7071068f, 0.7071068f, 0.7071068f};
    if (out.xoverType == 0) {
      if (sections == 1) q[0] = 0.5f;
      if (sections == 2) q[0] = q[1] = 0.7071068f;
      if (sections == 4) {
        q[0] = q[2] = 0.5411961f;
        q[1] = q[3] = 1.3065630f;
      }
    } else if (out.xoverType == 1) {
      if (sections == 2) { q[0] = butterworthQ[1]; q[1] = butterworthQ[2]; }
      if (sections == 4) memcpy(q, butterworthQ8, sizeof(q));
    } else {
      if (sections == 1) q[0] = besselQ[0];
      if (sections == 2) { q[0] = besselQ[1]; q[1] = besselQ[2]; }
      if (sections == 4) { q[0] = 0.5060f; q[1] = 0.5596f; q[2] = 0.7109f; q[3] = besselQ[3]; }
    }

    for (int stage = 0; stage < 4; stage++) {
      if (stage < sections) {
        outHPF[ch][stage].setHPF(out.hpfFreq, q[stage]);
        outLPF[ch][stage].setLPF(out.lpfFreq, q[stage]);
      } else {
        outHPF[ch][stage].setIdentity();
        outLPF[ch][stage].setIdentity();
      }
    }
    for (int p = 0; p < 9; p++) {
      outPEQ[ch][p].setPeaking(out.peqFreq[p], out.peqQ[p], out.peqGain[p]);
    }
  }
  if (presetMutex != NULL) xSemaphoreGive(presetMutex);
}

// ==========================================
// 6. MANAJEMEN PRESET & MEMORI NVS (CRC32)
// ==========================================
void loadFactoryPreset(uint8_t idx) {
  memset(&currentPreset, 0, sizeof(SystemPreset));
  currentPreset.inputMode = 0;
  currentPreset.masterGainDB = 0.0f;
  for (int i = 0; i < 2; i++) {
    currentPreset.in[i].gateThreshDB = -50.0f;
    currentPreset.in[i].limiterThreshDB = 0.0f;
    currentPreset.in[i].limiterRatio = 10.0f;
    currentPreset.in[i].limiterAttackMs = 5.0f;
    currentPreset.in[i].limiterReleaseMs = 100.0f;
    for (int b = 0; b < 9; b++) {
      currentPreset.in[i].peqFreq[b] = PEQ_DEFAULT_FREQS[b];
      currentPreset.in[i].peqQ[b] = 1.0f;
    }
  }
  for (int o = 0; o < 4; o++) {
    currentPreset.out[o].hpfFreq = 20.0f;
    currentPreset.out[o].lpfFreq = 20000.0f;
    currentPreset.out[o].limThreshDB = 0.0f;
    currentPreset.out[o].xoverType = 0;
    currentPreset.out[o].xoverSlope = 24;
    currentPreset.out[o].limiterRatio = 10.0f;
    currentPreset.out[o].limiterAttackMs = 1.0f;
    currentPreset.out[o].limiterReleaseMs = 100.0f;
    for (int p = 0; p < 9; p++) {
      currentPreset.out[o].peqFreq[p] = PEQ_DEFAULT_FREQS[p];
      currentPreset.out[o].peqQ[p] = 1.0f;
    }
  }

  if (idx == 0) {
    strcpy(currentPreset.name, "P1: 2WAY ST");
    currentPreset.out[0].routeSrc = 0; currentPreset.out[0].hpfFreq = 35; currentPreset.out[0].lpfFreq = 100;
    currentPreset.out[1].routeSrc = 0; currentPreset.out[1].hpfFreq = 100; currentPreset.out[1].lpfFreq = 20000;
    currentPreset.out[2].routeSrc = 1; currentPreset.out[2].hpfFreq = 35; currentPreset.out[2].lpfFreq = 100;
    currentPreset.out[3].routeSrc = 1; currentPreset.out[3].hpfFreq = 100; currentPreset.out[3].lpfFreq = 20000;
  } else if (idx == 1) {
    strcpy(currentPreset.name, "P2: 3WAY MONO");
    for (int o = 0; o < 4; o++) currentPreset.out[o].routeSrc = 2;
    currentPreset.out[0].hpfFreq = 30;  currentPreset.out[0].lpfFreq = 90;
    currentPreset.out[1].hpfFreq = 90;  currentPreset.out[1].lpfFreq = 550;
    currentPreset.out[2].hpfFreq = 550; currentPreset.out[2].lpfFreq = 20000;
    currentPreset.out[3].hpfFreq = 60;  currentPreset.out[3].lpfFreq = 20000;
  } else if (idx == 2) {
    strcpy(currentPreset.name, "P3: 4WAY MONO");
    for (int o = 0; o < 4; o++) currentPreset.out[o].routeSrc = 2;
    currentPreset.out[0].hpfFreq = 30;   currentPreset.out[0].lpfFreq = 85;
    currentPreset.out[1].hpfFreq = 85;   currentPreset.out[1].lpfFreq = 350;
    currentPreset.out[2].hpfFreq = 350;  currentPreset.out[2].lpfFreq = 2800;
    currentPreset.out[3].hpfFreq = 2800; currentPreset.out[3].lpfFreq = 20000;
  } else {
    strcpy(currentPreset.name, "P4: FLAT USER");
    currentPreset.out[0].routeSrc = 0;
    currentPreset.out[1].routeSrc = 1;
    currentPreset.out[2].routeSrc = 0;
    currentPreset.out[3].routeSrc = 1;
  }
  updateAllDSPFilters();
}

void savePresetToNVS(uint8_t idx) {
  if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
  currentPreset.crc32 = esp_rom_crc32_le(0, (uint8_t*)&currentPreset, sizeof(SystemPreset) - sizeof(uint32_t));
  char key[12];
  sprintf(key, "preset_%d", idx);
  prefs.begin("dlms_nvs", false);
  prefs.putBytes(key, &currentPreset, sizeof(SystemPreset));
  prefs.putUChar("last_idx", idx);
  prefs.end();
  if (presetMutex != NULL) xSemaphoreGive(presetMutex);
  needSaveNVS = false;
}

void loadPresetFromNVS(uint8_t idx) {
  char key[12];
  sprintf(key, "preset_%d", idx);
  prefs.begin("dlms_nvs", true);
  if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
  size_t len = prefs.getBytes(key, &currentPreset, sizeof(SystemPreset));
  if (presetMutex != NULL) xSemaphoreGive(presetMutex);
  prefs.end();

  if (len == sizeof(SystemPreset)) {
    uint32_t calcCrc = esp_rom_crc32_le(0, (uint8_t*)&currentPreset, sizeof(SystemPreset) - sizeof(uint32_t));
    if (calcCrc == currentPreset.crc32) {
      updateAllDSPFilters();
      return;
    }
  }
  loadFactoryPreset(idx);
  savePresetToNVS(idx);
}

// ==========================================
// 7. TASK AUDIO REAL-TIME (CORE 1)
// ==========================================
float smoothToward(float current, float target, float timeMs) {
  float tauSamples = fmaxf(1.0f, timeMs * SAMPLE_RATE / 1000.0f);
  float alpha = 1.0f - expf(-1.0f / tauSamples);
  return current + alpha * (target - current);
}

float processGate(float sample, float thresholdDB, float &gateGain) {
  bool open = linearToDb(fabsf(sample)) >= thresholdDB;
  gateGain = smoothToward(gateGain, open ? 1.0f : 0.0f, open ? 2.0f : 250.0f);
  return sample * gateGain;
}

float processLimiter(float sample, float thresholdDB, float ratio, float attackMs, float releaseMs, float &envelope, float &gain) {
  float magnitude = fabsf(sample);
  float envTime = magnitude > envelope ? attackMs : releaseMs;
  envelope = smoothToward(envelope, magnitude, envTime);
  float levelDB = linearToDb(envelope);
  float targetGain = 1.0f;
  if (levelDB > thresholdDB) {
    float outputDB = thresholdDB + (levelDB - thresholdDB) / fmaxf(1.0f, ratio);
    targetGain = dbToLinear(outputDB - levelDB);
  }
  float gainTime = targetGain < gain ? attackMs : releaseMs;
  gain = smoothToward(gain, targetGain, gainTime);
  return sample * gain;
}

void audioDSPTask(void *pvParameters) {
  int32_t rxBuf[BLOCK_SIZE * 2];
  int32_t txBuf1[BLOCK_SIZE * 2];
  int32_t txBuf2[BLOCK_SIZE * 2];

  vTaskDelay(pdMS_TO_TICKS(350)); // Delay settle anti-pop
  const float rampStep = 1.0f / (SAMPLE_RATE * 2.0f);

  while (true) {
    size_t bytesRead = 0;
    esp_err_t readErr = i2s_channel_read(i2sRxChan, (char*)rxBuf, sizeof(rxBuf), &bytesRead, portMAX_DELAY);
    if (readErr != ESP_OK || bytesRead != sizeof(rxBuf)) {
      vTaskDelay(1);
      continue;
    }

    if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
    float peakIn[2] = {0.0f, 0.0f};
    float peakOut[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    for (int i = 0; i < BLOCK_SIZE; i++) {
      if (rampGain < 1.0f) {
        rampGain += rampStep;
        if (rampGain > 1.0f) rampGain = 1.0f;
      }

      float inSample[2];
      inSample[0] = (float)(rxBuf[i * 2] >> 8) / 8388608.0f;
      inSample[1] = (float)(rxBuf[i * 2 + 1] >> 8) / 8388608.0f;

      if (currentPreset.inputMode == 1) {
        inSample[1] = inSample[0];
      } else if (currentPreset.inputMode == 2) {
        float mono = (inSample[0] + inSample[1]) * 0.5f;
        inSample[0] = mono;
        inSample[1] = mono;
      }

      for (int ch = 0; ch < 2; ch++) {
        InputParams &inP = currentPreset.in[ch];
        if (inP.mute) {
          inSample[ch] = 0.0f;
        } else {
          inSample[ch] *= dbToLinear(inP.gainDB);
          if (inP.phaseInvert) inSample[ch] = -inSample[ch];
          inSample[ch] = processGate(inSample[ch], inP.gateThreshDB, inputGateGain[ch]);
          for (int b = 0; b < 9; b++) inSample[ch] = inPEQ[ch][b].process(inSample[ch]);
          inSample[ch] = processLimiter(inSample[ch], inP.limiterThreshDB, inP.limiterRatio,
                                         inP.limiterAttackMs, inP.limiterReleaseMs,
                                         inputLimEnv[ch], inputLimiterGain[ch]);
        }
        if (fabsf(inSample[ch]) > peakIn[ch]) peakIn[ch] = fabsf(inSample[ch]);
      }

      float outSample[4];
      for (int ch = 0; ch < 4; ch++) {
        OutputParams &outP = currentPreset.out[ch];
        float sig = 0.0f;
        if (outP.routeSrc == 0) sig = inSample[0];
        else if (outP.routeSrc == 1) sig = inSample[1];
        else sig = (inSample[0] + inSample[1]) * 0.5f;

        if (outP.mute) {
          sig = 0.0f;
        } else {
          int delaySamples = (int)(outP.delayMs * SAMPLE_RATE / 1000.0f);
          if (delaySamples >= MAX_DELAY_SAMP) delaySamples = MAX_DELAY_SAMP - 1;
          delayBuffer[ch][delayWriteIdx[ch]] = sig;
          int readIdx = delayWriteIdx[ch] - delaySamples;
          if (readIdx < 0) readIdx += MAX_DELAY_SAMP;
          sig = delayBuffer[ch][readIdx];
          delayWriteIdx[ch] = (delayWriteIdx[ch] + 1) % MAX_DELAY_SAMP;

          for (int stage = 0; stage < 4; stage++) {
            sig = outHPF[ch][stage].process(sig);
            sig = outLPF[ch][stage].process(sig);
          }
          for (int p = 0; p < 9; p++) sig = outPEQ[ch][p].process(sig);

          sig *= dbToLinear(outP.gainDB);
          sig = processGate(sig, -50.0f, outputGateGain[ch]);
          sig *= dbToLinear(currentPreset.masterGainDB);
          if (outP.phaseInvert) sig = -sig;

          float beforeLimiter = sig;
          sig = processLimiter(sig, outP.limThreshDB, outP.limiterRatio,
                               outP.limiterAttackMs, outP.limiterReleaseMs,
                               limEnv[ch], limiterGain[ch]);
          grOut[ch] = limiterGain[ch] < 0.9999f ? linearToDb(limiterGain[ch]) : 0.0f;
          (void)beforeLimiter;
        }

        sig *= rampGain;
        sig = constrain(sig, -1.0f, 1.0f);
        outSample[ch] = sig;
        if (fabsf(sig) > peakOut[ch]) peakOut[ch] = fabsf(sig);
      }

      txBuf1[i * 2]     = floatToPcm32(outSample[0]);
      txBuf1[i * 2 + 1] = floatToPcm32(outSample[1]);
      txBuf2[i * 2]     = floatToPcm32(outSample[2]);
      txBuf2[i * 2 + 1] = floatToPcm32(outSample[3]);
    }

    if (presetMutex != NULL) xSemaphoreGive(presetMutex);

    size_t bytesWritten = 0;
    i2s_channel_write(i2sTx1Chan, (const char*)txBuf1, sizeof(txBuf1), &bytesWritten, portMAX_DELAY);
    bytesWritten = 0;
    i2s_channel_write(i2sTx2Chan, (const char*)txBuf2, sizeof(txBuf2), &bytesWritten, portMAX_DELAY);

    for (int c = 0; c < 2; c++) vuIn[c] = linearToDb(peakIn[c]);
    for (int c = 0; c < 4; c++) vuOut[c] = linearToDb(peakOut[c]);
  }
}

// ==========================================
// 8. INTERRUPT ROTARY ENCODER
// ==========================================
void IRAM_ATTR isrEncoder() {
  static int8_t transitionCount = 0;
  uint8_t state = (digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT);
  uint8_t transition = (encoderState << 2) | state;
  switch (transition) {
    case 0x1: case 0x7: case 0xE: case 0x8: transitionCount--; break;
    case 0x2: case 0xB: case 0xD: case 0x4: transitionCount++; break;
    default: break;
  }
  if (transitionCount >= 4) {
    encoderPos++;
    transitionCount = 0;
  } else if (transitionCount <= -4) {
    encoderPos--;
    transitionCount = 0;
  }
  encoderState = state;
}

// ==========================================
// 9. ANTARMUKA LAYAR TFT ST7789 (320x240)
// ==========================================
void drawBootSplash() {
  tft.fillScreen(ST77XX_BLACK);
  const char* logo = "SHELIN_AUDIO";
  const int textWidth = 144;
  const int targetX = (320 - textWidth) / 2;
  int previousX = -textWidth;
  tft.setTextSize(2);
  for (int x = -textWidth; x <= targetX; x += 8) {
    if (x > -textWidth) tft.fillRect(previousX - 3, 90, textWidth + 12, 40, ST77XX_BLACK);
    tft.setTextColor(0x001F);
    tft.setCursor(x + 2, 98);
    tft.print(logo);
    tft.setTextColor(0x03FF);
    tft.setCursor(x + 1, 97);
    tft.print(logo);
    tft.setTextColor(0x7DFF);
    tft.setCursor(x, 96);
    tft.print(logo);
    previousX = x;
    delay(18);
  }
  delay(400);
}

void drawVUScreen() {
  tft.fillRect(0, 0, 320, 28, 0x18E3);
  tft.setTextColor(ST77XX_YELLOW);
  tft.setTextSize(2);
  tft.setCursor(8, 6);
  tft.print(currentPreset.name);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(215, 10);
  tft.printf("CH: OUT %d", activeOutCh + 1);

  const char* labels[6] = {"IN A", "IN B", "OUT 1", "OUT 2", "OUT 3", "OUT 4"};
  float vals[6] = {vuIn[0], vuIn[1], vuOut[0], vuOut[1], vuOut[2], vuOut[3]};

  for (int i = 0; i < 6; i++) {
    int y = 42 + (i * 31);
    bool isSelectedOut = (i >= 2 && (i - 2) == activeOutCh);
    tft.setTextColor(isSelectedOut ? ST77XX_CYAN : ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(8, y);
    tft.print(labels[i]);

    int activeSegs = map(constrain((int)vals[i], -48, 0), -48, 0, 0, 16);
    for (int s = 0; s < 16; s++) {
      int x = 80 + (s * 14);
      uint16_t color = 0x2104;
      if (s < activeSegs) {
        if (s < 11) color = ST77XX_GREEN;
        else if (s < 14) color = ST77XX_YELLOW;
        else color = ST77XX_RED;
      }
      tft.fillRect(x, y, 11, 16, color);
    }
  }
}

void drawMenuTile(uint8_t i) {
  const char* tiles[9] = {
    "BACK VU", "MATRIX", "INPUT A/B",
    "OUT 1-4", "X-OVER", "GEQ 9-BND",
    "LIMITER", "COPY CH", "SYSTEM"
  };

  int col = i % 3;
  int row = i / 3;
  int x = 10 + col * 102;
  int y = 12 + row * 74;
  uint16_t bg = (i == selectedMenu) ? ST77XX_BLUE : 0x18E3;
  uint16_t border = (i == selectedMenu) ? ST77XX_CYAN : ST77XX_WHITE;

  tft.fillRoundRect(x, y, 96, 66, 6, bg);
  tft.drawRoundRect(x, y, 96, 66, 6, border);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(1);
  tft.setCursor(x + 12, y + 28);
  tft.print(tiles[i]);
}

void drawMainMenu9Tile() {
  tft.fillScreen(ST77XX_BLACK);
  for (uint8_t i = 0; i < 9; i++) drawMenuTile(i);
}

void drawGEQScreen(bool full = true) {
  if (full) {
    tft.fillScreen(ST77XX_BLACK);
    tft.fillRect(0, 0, 320, 24, 0x18E3);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(8, 4);
    tft.printf("GEQ 9-BAND: OUT %d", activeOutCh + 1);
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_CYAN);
    tft.setCursor(220, 8);
    tft.print("[Hold: Back]");
  }

  int zeroY = 125;
  if (full) tft.drawFastHLine(10, zeroY, 300, 0x4208);

  const char* freqLabels[9] = {"32", "64", "125", "250", "500", "1k", "2k", "4k", "8k"};
  const uint16_t barColors[9] = {
    0xF800, 0xFB20, 0xFFE0, 0x87E0, 0x07E0, 0x07F5, 0x051F, 0x781F, 0xF81F
  };

  for (int b = 0; b < 9; b++) {
    int x = 14 + (b * 33);
    if (!full) tft.fillRect(x - 1, 30, 25, 196, ST77XX_BLACK);
    float gain = currentPreset.out[activeOutCh].peqGain[b];
    int barH = map((int)(gain * 10), -150, 150, -75, 75);

    tft.drawRect(x, 45, 22, 160, (b == subParamIdx) ? ST77XX_WHITE : 0x2945);
    if (barH > 0) tft.fillRect(x + 2, zeroY - barH, 18, barH, barColors[b]);
    else if (barH < 0) tft.fillRect(x + 2, zeroY, 18, -barH, barColors[b]);

    tft.setTextColor((b == subParamIdx) ? ST77XX_YELLOW : ST77XX_WHITE);
    tft.setTextSize(1);
    tft.setCursor(x + 2, 212);
    tft.print(freqLabels[b]);
    tft.setCursor(x, 32);
    tft.printf("%+.0f", gain);
  }
  tft.drawFastHLine(10, zeroY, 300, 0x4208);
}

float calcXoverMagDB(int ch, float f) {
  float hpf = currentPreset.out[ch].hpfFreq;
  float lpf = currentPreset.out[ch].lpfFreq;
  float magHPF = -10.0f * log10f(1.0f + powf(hpf / f, 8.0f));
  float magLPF = -10.0f * log10f(1.0f + powf(f / lpf, 8.0f));
  return magHPF + magLPF;
}

void drawXoverScreen(bool full = true) {
  if (full) {
    tft.fillScreen(ST77XX_BLACK);
    tft.fillRect(0, 0, 320, 24, 0x18E3);
    tft.setTextColor(CH_COLORS[activeOutCh]);
    tft.setTextSize(2);
    tft.setCursor(8, 4);
    tft.printf("X-OVER OUT %d (LR24)", activeOutCh + 1);
  }

  int gx = 32, gy = 32, gw = 276, gh = 150;
  if (!full) tft.fillRect(gx, gy, gw, gh + 20, ST77XX_BLACK);
  tft.drawRect(gx, gy, gw, gh, 0x4208);

  int y0dB = gy + 20;
  tft.drawFastHLine(gx, y0dB, gw, 0x632C);
  tft.drawFastHLine(gx, y0dB + 40, gw, 0x2945);
  tft.drawFastHLine(gx, y0dB + 80, gw, 0x2945);

  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(1);
  tft.setCursor(4, y0dB - 3); tft.print("0dB");
  tft.setCursor(4, y0dB + 37); tft.print("-12");
  tft.setCursor(4, y0dB + 77); tft.print("-24");

  const float gridFreqs[5] = {20, 100, 1000, 10000, 20000};
  const char* gridNames[5] = {"20", "100", "1k", "10k", "20k"};
  for (int i = 0; i < 5; i++) {
    int px = gx + (int)(gw * (log10f(gridFreqs[i]) - log10f(20.0f)) / 3.0f);
    tft.drawFastVLine(px, gy, gh, 0x2945);
    tft.setCursor(px - 8, gy + gh + 4);
    tft.print(gridNames[i]);
  }

  for (int ch = 0; ch < 4; ch++) {
    int prevX = -1, prevY = -1;
    for (int px = 0; px < gw; px += 2) {
      float freq = 20.0f * powf(1000.0f, (float)px / (float)gw);
      float db = constrain(calcXoverMagDB(ch, freq), -38.0f, 6.0f);
      int py = y0dB - (int)(db * (40.0f / 12.0f));
      py = constrain(py, gy + 1, gy + gh - 1);

      if (prevX != -1) {
        tft.drawLine(gx + prevX, prevY, gx + px, py, CH_COLORS[ch]);
        if (ch == activeOutCh) {
          tft.drawLine(gx + prevX, prevY + 1, gx + px, py + 1, CH_COLORS[ch]);
        }
      }
      prevX = px;
      prevY = py;
    }
  }

  tft.fillRect(0, 202, 320, 38, 0x1082);
  tft.setTextSize(2);
  tft.setTextColor(subParamIdx == 0 ? ST77XX_YELLOW : ST77XX_WHITE);
  tft.setCursor(10, 212);
  tft.printf("HPF:%.0fHz", currentPreset.out[activeOutCh].hpfFreq);

  tft.setTextColor(subParamIdx == 1 ? ST77XX_YELLOW : ST77XX_WHITE);
  tft.setCursor(165, 212);
  tft.printf("LPF:%.0fHz", currentPreset.out[activeOutCh].lpfFreq);
}

void drawLimiterScreen(bool full = true) {
  if (full) {
    tft.fillScreen(ST77XX_BLACK);
    tft.fillRect(0, 0, 320, 24, 0x18E3);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(8, 4);
    tft.printf("LIMITER: OUT %d", activeOutCh + 1);
  }

  int bx = 25, by = 35, size = 150;
  if (!full) tft.fillRect(bx, by, size + 1, size + 1, ST77XX_BLACK);
  tft.drawRect(bx, by, size, size, ST77XX_WHITE);
  tft.drawLine(bx, by + size, bx + size, by, 0x4208);

  float thresh = currentPreset.out[activeOutCh].limThreshDB;
  int kneeOffset = map((int)thresh, -30, 0, 0, size);

  tft.drawLine(bx, by + size, bx + kneeOffset, by + size - kneeOffset, ST77XX_GREEN);
  tft.drawFastHLine(bx + kneeOffset, by + size - kneeOffset, size - kneeOffset, ST77XX_RED);
  tft.fillCircle(bx + kneeOffset, by + size - kneeOffset, 4, ST77XX_YELLOW);

  tft.setTextSize(2);
  tft.setTextColor(ST77XX_YELLOW);
  if (!full) tft.fillRect(185, 40, 130, 55, ST77XX_BLACK);
  tft.setCursor(190, 45);
  tft.print("THRESH:");
  tft.setCursor(190, 68);
  tft.printf("%.1f dB", thresh);

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(190, 105);
  tft.print("GAIN REDUCTION:");

  tft.drawRect(190, 120, 115, 22, ST77XX_WHITE);
  tft.fillRect(192, 122, 111, 18, ST77XX_BLACK);
  int grWidth = map(constrain((int)grOut[activeOutCh], -20, 0), 0, -20, 0, 111);
  tft.fillRect(192, 122, grWidth, 18, ST77XX_RED);

  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(190, 152);
  tft.printf("%.1f dB", grOut[activeOutCh]);
}

void drawMatrixScreen(bool full = true) {
  if (full) {
    tft.fillScreen(ST77XX_BLACK);
    tft.fillRect(0, 0, 320, 28, 0x18E3);
    tft.setTextColor(ST77XX_CYAN);
    tft.setTextSize(2);
    tft.setCursor(8, 6);
    tft.print("MATRIX 2-IN / 4-OUT");
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_YELLOW);
    tft.setCursor(12, 208);
    tft.print("Turn: route selected OUT   Click: next OUT");
  }

  const char* sources[3] = {"INPUT A", "INPUT B", "A + B MONO"};
  for (uint8_t out = 0; out < 4; out++) {
    int y = 38 + out * 39;
    bool selected = out == subParamIdx;
    tft.fillRoundRect(20, y, 280, 32, 4, selected ? ST77XX_BLUE : 0x18E3);
    tft.drawRoundRect(20, y, 280, 32, 4, selected ? ST77XX_CYAN : 0x4208);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(2);
    tft.setCursor(38, y + 9);
    tft.printf("OUT %u", out + 1);
    tft.setTextColor(selected ? ST77XX_YELLOW : ST77XX_WHITE);
    tft.setCursor(146, y + 9);
    tft.print(sources[currentPreset.out[out].routeSrc]);
  }
}

void drawInputScreen(bool full = true) {
  InputParams &in = currentPreset.in[activeInCh];
  if (full) {
    tft.fillScreen(ST77XX_BLACK);
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_YELLOW);
    tft.setCursor(12, 198);
    tft.print("Turn: adjust   Click: next parameter");
    tft.setCursor(12, 214);
    tft.print("Hold: back to main menu");
  }
  tft.fillRect(0, 0, 320, 28, 0x18E3);
  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(2);
  tft.setCursor(8, 6);
  tft.printf("INPUT SETTINGS  %u/19", subParamIdx + 1);

  for (uint8_t channel = 0; channel < 2; channel++) {
    int y = 34 + channel * 28;
    uint16_t color = channel == activeInCh ? ST77XX_BLUE : 0x18E3;
    tft.fillRoundRect(34, y, 252, 23, 4, color);
    tft.drawRoundRect(34, y, 252, 23, 4, channel == activeInCh ? ST77XX_CYAN : 0x4208);
    tft.setTextColor(ST77XX_WHITE);
    tft.setTextSize(1);
    tft.setCursor(52, y + 8);
    tft.printf("INPUT %c  %s", channel == 0 ? 'A' : 'B',
               channel == activeInCh ? "< SELECTED >" : "Click PARAM 19 to select");
  }

  tft.fillRect(0, 91, 320, 40, ST77XX_BLACK);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(2);
  tft.setCursor(12, 96);
  switch (subParamIdx) {
    case 0: tft.printf("Gain: %+.1f dB", in.gainDB); break;
    case 1: tft.printf("Noise gate: %.1f dB", in.gateThreshDB); break;
    case 2: tft.printf("Limiter: %.1f dB", in.limiterThreshDB); break;
    case 3: tft.printf("Ratio: %.1f:1", in.limiterRatio); break;
    case 4: tft.printf("Attack: %.2f ms", in.limiterAttackMs); break;
    case 5: tft.printf("Release: %.1f ms", in.limiterReleaseMs); break;
    default:
      if (subParamIdx < 15) tft.printf("PEQ %u gain: %+.1f dB", subParamIdx - 5, in.peqGain[subParamIdx - 6]);
      else if (subParamIdx == 15) tft.printf("Mute: %s", in.mute ? "ON" : "OFF");
      else if (subParamIdx == 16) tft.printf("Phase invert: %s", in.phaseInvert ? "ON" : "OFF");
      else if (subParamIdx == 17) tft.printf("Input mode: %s", currentPreset.inputMode == 0 ? "STEREO" : (currentPreset.inputMode == 1 ? "B=A" : "A+B MONO"));
      else tft.printf("Selected input: %c", activeInCh ? 'B' : 'A');
      break;
  }
  tft.fillRect(0, 154, 320, 28, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(12, 160);
  tft.printf("PEQ frequency %.1f Hz, Q %.2f", in.peqFreq[subParamIdx >= 6 && subParamIdx < 15 ? subParamIdx - 6 : 0],
             in.peqQ[subParamIdx >= 6 && subParamIdx < 15 ? subParamIdx - 6 : 0]);
}

void drawSystemScreen(bool full = true) {
  if (full) tft.fillScreen(ST77XX_BLACK);
  tft.fillRect(0, 0, 320, 28, 0x18E3);
  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(2);
  tft.setCursor(8, 6);
  tft.printf("SYSTEM %u/4", subParamIdx + 1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(12, 58);
  tft.fillRect(0, 48, 320, 40, ST77XX_BLACK);
  switch (subParamIdx) {
    case 0: tft.printf("Master: %.1f dB", currentPreset.masterGainDB); break;
    case 1: tft.printf("Link IN L/R: %s", currentPreset.linkInputAB ? "ON" : "OFF"); break;
    case 2: tft.printf("Link OUT 1/2: %s", currentPreset.linkOut12 ? "ON" : "OFF"); break;
    default: tft.printf("Link OUT 3/4: %s", currentPreset.linkOut34 ? "ON" : "OFF"); break;
  }
  tft.setTextSize(1);
  tft.setCursor(12, 110);
  tft.print("Turn: adjust / toggle   Click: next");
  tft.setCursor(12, 130);
  tft.print("Changes auto-save to active preset");
}

void drawCopyScreen(bool full = true) {
  if (full) tft.fillScreen(ST77XX_BLACK);
  tft.fillRect(0, 0, 320, 28, 0x18E3);
  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(2);
  tft.setCursor(8, 6);
  tft.print("COPY OUTPUT");
  tft.fillRect(0, 50, 320, 60, ST77XX_BLACK);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(12, 58);
  tft.printf("Source: OUT %u", activeOutCh + 1);
  tft.setCursor(12, 90);
  if (copyTargetOut == 4) tft.print("Destination: ALL OUTPUTS");
  else tft.printf("Destination: OUT %u", copyTargetOut + 1);
  tft.setTextSize(1);
  tft.fillRect(0, 126, 320, 65, ST77XX_BLACK);
  tft.setTextColor(subParamIdx == 0 ? ST77XX_YELLOW : ST77XX_WHITE);
  tft.setCursor(12, 132);
  tft.print("Turn to select destination");
  tft.setTextColor(subParamIdx == 1 ? ST77XX_YELLOW : ST77XX_WHITE);
  tft.setCursor(12, 151);
  tft.print(copyConfirmArmed ? "Click again to CONFIRM copy" : "Click: continue, then click twice to copy");
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(12, 186);
  tft.print("EQ/crossover included; hold to cancel");
}

void handleUIControls() {
  static int lastEnc = 0;
  int diff = encoderPos - lastEnc;
  if (diff != 0) {
    lastEnc = encoderPos;
    lastEditTime = millis();

    if (uiScreen == 0) {
      activeOutCh = ((activeOutCh + diff) % 4 + 4) % 4;
    } else if (uiScreen == 1) {
      uint8_t previousMenu = selectedMenu;
      selectedMenu = ((selectedMenu + diff) % 9 + 9) % 9;
      if (selectedMenu != previousMenu) {
        drawMenuTile(previousMenu);
        drawMenuTile(selectedMenu);
      }
    } else if (uiScreen == 2) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      float &g = currentPreset.out[activeOutCh].peqGain[subParamIdx];
      g = constrain(g + diff * 0.5f, -15.0f, 15.0f);
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      updateAllDSPFilters();
      needSaveNVS = true;
      drawGEQScreen(false);
    } else if (uiScreen == 3) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      if (subParamIdx == 0) {
        float step = (currentPreset.out[activeOutCh].hpfFreq < 200) ? 5.0f : 25.0f;
        currentPreset.out[activeOutCh].hpfFreq = constrain(currentPreset.out[activeOutCh].hpfFreq + diff * step, 20.0f, 18000.0f);
      } else {
        float step = (currentPreset.out[activeOutCh].lpfFreq < 500) ? 10.0f : 100.0f;
        currentPreset.out[activeOutCh].lpfFreq = constrain(currentPreset.out[activeOutCh].lpfFreq + diff * step, 40.0f, 20000.0f);
      }
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      updateAllDSPFilters();
      needSaveNVS = true;
      drawXoverScreen(false);
    } else if (uiScreen == 4) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      currentPreset.out[activeOutCh].limThreshDB = constrain(currentPreset.out[activeOutCh].limThreshDB + diff * 0.5f, -40.0f, 0.0f);
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      needSaveNVS = true;
      drawLimiterScreen(false);
    } else if (uiScreen == 5) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      InputParams &in = currentPreset.in[activeInCh];
      switch (subParamIdx) {
        case 0: in.gainDB = constrain(in.gainDB + diff * 0.5f, -12.0f, 12.0f); break;
        case 1: in.gateThreshDB = constrain(in.gateThreshDB + diff, -80.0f, -20.0f); break;
        case 2: in.limiterThreshDB = constrain(in.limiterThreshDB + diff * 0.5f, -40.0f, 0.0f); break;
        case 3: in.limiterRatio = constrain(in.limiterRatio + diff * 0.5f, 1.0f, 20.0f); break;
        case 4: in.limiterAttackMs = constrain(in.limiterAttackMs + diff * 0.05f, 0.05f, 100.0f); break;
        case 5: in.limiterReleaseMs = constrain(in.limiterReleaseMs + diff * 10.0f, 10.0f, 2000.0f); break;
        default:
          if (subParamIdx < 15) in.peqGain[subParamIdx - 6] = constrain(in.peqGain[subParamIdx - 6] + diff * 0.5f, -15.0f, 15.0f);
          else if (subParamIdx == 15) in.mute = !in.mute;
          else if (subParamIdx == 16) in.phaseInvert = !in.phaseInvert;
          else if (subParamIdx == 17) currentPreset.inputMode = (currentPreset.inputMode + (diff > 0 ? 1 : 2)) % 3;
          else activeInCh = ((activeInCh + diff) % 2 + 2) % 2;
          break;
      }
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      updateAllDSPFilters();
      needSaveNVS = true;
      drawInputScreen(false);
    } else if (uiScreen == 6) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      if (subParamIdx == 0) currentPreset.masterGainDB = constrain(currentPreset.masterGainDB - diff * 0.5f, -60.0f, 0.0f);
      else if (subParamIdx == 1) currentPreset.linkInputAB = !currentPreset.linkInputAB;
      else if (subParamIdx == 2) currentPreset.linkOut12 = !currentPreset.linkOut12;
      else currentPreset.linkOut34 = !currentPreset.linkOut34;
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      needSaveNVS = true;
      drawSystemScreen(false);
    } else if (uiScreen == 8) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      uint8_t &source = currentPreset.out[subParamIdx].routeSrc;
      source = (uint8_t)((source + diff % 3 + 3) % 3);
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      needSaveNVS = true;
      drawMatrixScreen(false);
    } else if (uiScreen == 7 && subParamIdx == 0) {
      int next = (int)copyTargetOut + diff;
      next = ((next % 5) + 5) % 5;
      while (next == activeOutCh) next = (next + (diff > 0 ? 1 : 4)) % 5;
      copyTargetOut = (uint8_t)next;
      copyConfirmArmed = false;
      drawCopyScreen(false);
    }
  }

  bool isPressed = (digitalRead(ENC_SW) == LOW);
  if (isPressed && btnDownTime == 0) {
    btnDownTime = millis();
    btnHeld = false;
  } else if (isPressed && !btnHeld && (millis() - btnDownTime >= 750)) {
    btnHeld = true;
    uiScreen = 1;
    drawMainMenu9Tile();
  } else if (!isPressed && btnDownTime > 0) {
    unsigned long pressDur = millis() - btnDownTime;
    btnDownTime = 0;
    if (!btnHeld && pressDur >= 25) {
      if (uiScreen == 0) {
        uiScreen = 1;
        drawMainMenu9Tile();
      } else if (uiScreen == 1) {
        if (selectedMenu == 0) { uiScreen = 0; tft.fillScreen(ST77XX_BLACK); }
        else if (selectedMenu == 1) { uiScreen = 8; subParamIdx = 0; drawMatrixScreen(); }
        else if (selectedMenu == 2) { uiScreen = 5; subParamIdx = 0; drawInputScreen(); }
        else if (selectedMenu == 3) { uiScreen = 0; tft.fillScreen(ST77XX_BLACK); }
        else if (selectedMenu == 4) { uiScreen = 3; subParamIdx = 0; drawXoverScreen(); }
        else if (selectedMenu == 5) { uiScreen = 2; subParamIdx = 0; drawGEQScreen(); }
        else if (selectedMenu == 6) { uiScreen = 4; subParamIdx = 0; drawLimiterScreen(); }
        else if (selectedMenu == 7) {
          uiScreen = 7;
          subParamIdx = 0;
          copyTargetOut = activeOutCh == 0 ? 1 : 0;
          copyConfirmArmed = false;
          drawCopyScreen();
        }
        else if (selectedMenu == 8) { uiScreen = 6; subParamIdx = 0; drawSystemScreen(); }
      } else if (uiScreen == 2) {
        subParamIdx = (subParamIdx + 1) % 9;
        drawGEQScreen(false);
      } else if (uiScreen == 3) {
        subParamIdx = (subParamIdx + 1) % 2;
        drawXoverScreen(false);
      } else if (uiScreen == 5) {
        subParamIdx = (subParamIdx + 1) % 19;
        drawInputScreen(false);
      } else if (uiScreen == 6) {
        subParamIdx = (subParamIdx + 1) % 4;
        drawSystemScreen(false);
      } else if (uiScreen == 8) {
        subParamIdx = (subParamIdx + 1) % 4;
        drawMatrixScreen(false);
      } else if (uiScreen == 7) {
        if (subParamIdx == 0) {
          subParamIdx = 1;
          copyConfirmArmed = false;
        } else if (!copyConfirmArmed) {
          copyConfirmArmed = true;
        } else {
          if (copyTargetOut != activeOutCh) {
            if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
            OutputParams source = currentPreset.out[activeOutCh];
            if (copyTargetOut == 4) {
              for (int ch = 0; ch < 4; ch++) if (ch != activeOutCh) currentPreset.out[ch] = source;
            } else {
              currentPreset.out[copyTargetOut] = source;
            }
            if (presetMutex != NULL) xSemaphoreGive(presetMutex);
            updateAllDSPFilters();
            needSaveNVS = true;
            lastEditTime = millis();
          }
          uiScreen = 0;
          copyConfirmArmed = false;
          drawVUScreen();
          return;
        }
        drawCopyScreen();
      }
    }
  }
}

// ==========================================
// 10. WEB CONSOLE WI-FI AP (192.168.4.1)
// ==========================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="id"><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>HUDA-DSP-2X4 Console</title>
<style>
  :root{--bg:#0d1117;--card:#161b22;--accent:#00e5ff;--text:#e6edf3;--border:#30363d}
  body{font-family:system-ui,sans-serif;background:var(--bg);color:var(--text);margin:0;padding:12px}
  .header{display:flex;justify-content:space-between;align-items:center;border-bottom:1px solid var(--border);padding-bottom:10px;margin-bottom:12px}
  .header h2{margin:0;color:var(--accent);font-size:1.2rem}
  .vu-grid{display:grid;grid-template-columns:repeat(6,1fr);gap:6px;background:var(--card);padding:10px;border-radius:8px;border:1px solid var(--border);margin-bottom:12px}
  .vu-col{text-align:center;font-size:0.75rem}
  .vu-bar-bg{height:60px;width:14px;background:#21262d;margin:4px auto;border-radius:3px;position:relative;overflow:hidden;display:flex;align-items:flex-end}
  .vu-fill{width:100%;height:0%;background:linear-gradient(to top,#2ea043 70%,#d29922 88%,#f85149 100%);transition:height 0.08s}
  .tabs{display:flex;gap:4px;overflow-x:auto;margin-bottom:12px}
  .tab-btn{background:var(--card);color:var(--text);border:1px solid var(--border);padding:8px 12px;border-radius:6px;cursor:pointer;white-space:nowrap}
  .tab-btn.active{background:var(--accent);color:#000;font-weight:bold}
  .panel{display:none;background:var(--card);padding:14px;border-radius:8px;border:1px solid var(--border)}
  .panel.active{display:block}
  .row{display:flex;flex-wrap:wrap;gap:12px;align-items:center;margin-bottom:10px}
  label{font-size:0.85rem;color:#8b949e}
  select,input[type=number],input[type=range]{background:#0d1117;color:#fff;border:1px solid var(--border);padding:6px;border-radius:4px}
  .geq-box{display:grid;grid-template-columns:repeat(9,1fr);gap:4px;text-align:center;margin-top:10px}
  .geq-col input[type=range]{writing-mode:bt-lr;-webkit-appearance:slider-vertical;width:20px;height:110px}
  .peq-row{display:grid;grid-template-columns:32px minmax(88px,1fr) minmax(72px,.7fr) minmax(88px,1fr);gap:6px;align-items:center;margin:8px 0}
  .peq-row input[type=number]{width:100%;box-sizing:border-box}
  .peq-row input[type=range]{width:100%;padding:0}
  .btn{background:#238636;color:#fff;border:none;padding:8px 14px;border-radius:6px;cursor:pointer;font-weight:bold}
</style></head><body>

<div class="header">
  <h2>HUDA AUDIO — DLMS 2×4</h2>
  <button class="btn" onclick="saveNVS()">💾 SAVE NVS</button>
</div>

<div class="vu-grid">
  <div class="vu-col">IN A<div class="vu-bar-bg"><div id="vu_in0" class="vu-fill"></div></div><span id="db_in0">-60</span></div>
  <div class="vu-col">IN B<div class="vu-bar-bg"><div id="vu_in1" class="vu-fill"></div></div><span id="db_in1">-60</span></div>
  <div class="vu-col">OUT 1<div class="vu-bar-bg"><div id="vu_out0" class="vu-fill"></div></div><span id="db_out0">-60</span></div>
  <div class="vu-col">OUT 2<div class="vu-bar-bg"><div id="vu_out1" class="vu-fill"></div></div><span id="db_out1">-60</span></div>
  <div class="vu-col">OUT 3<div class="vu-bar-bg"><div id="vu_out2" class="vu-fill"></div></div><span id="db_out2">-60</span></div>
  <div class="vu-col">OUT 4<div class="vu-bar-bg"><div id="vu_out3" class="vu-fill"></div></div><span id="db_out3">-60</span></div>
</div>

<div class="tabs">
  <button class="tab-btn active" onclick="openTab('tab_xover',this)">X-Over & Delay</button>
  <button class="tab-btn" onclick="openTab('tab_geq',this)">Output PEQ</button>
  <button class="tab-btn" onclick="openTab('tab_input',this)">Input DSP</button>
  <button class="tab-btn" onclick="openTab('tab_inputpeq',this)">Input PEQ</button>
  <button class="tab-btn" onclick="openTab('tab_lim',this)">Dynamics</button>
  <button class="tab-btn" onclick="openTab('tab_system',this)">Master / Link / Copy</button>
  <button class="tab-btn" onclick="openTab('tab_preset',this)">Preset</button>
</div>

<div class="row">
  <label>Pilih Output:</label>
  <select id="selCh" onchange="loadChannelUI()">
    <option value="0">OUT 1 (Sub / Low)</option>
    <option value="1">OUT 2 (Low-Mid / Top L)</option>
    <option value="2">OUT 3 (Mid / Sub R)</option>
    <option value="3">OUT 4 (High / Top R)</option>
  </select>
</div>

<div id="tab_xover" class="panel active">
  <div class="row">
    <div><label>Source Matrix:</label><br>
      <select id="routeSrc" onchange="sendDSP()">
        <option value="0">IN A</option><option value="1">IN B</option><option value="2">MONO (A+B)</option>
      </select>
    </div>
    <div><label>HPF (20-20k Hz):</label><br><input type="number" id="hpf" value="35" min="20" max="20000" onchange="sendDSP()"></div>
    <div><label>LPF (20-20k Hz):</label><br><input type="number" id="lpf" value="100" min="20" max="20000" onchange="sendDSP()"></div>
    <div><label>Delay (0-300 ms):</label><br><input type="number" id="dly" value="0" step="0.5" min="0" max="300" onchange="sendDSP()"></div>
    <div><label>Gain (-12..+12 dB):</label><br><input type="number" id="outGain" value="0" step="0.5" min="-12" max="12" onchange="sendDSP()"></div>
    <div><label>Filter:</label><br><select id="xoverType" onchange="sendDSP()"><option value="0">Linkwitz-Riley</option><option value="1">Butterworth</option><option value="2">Bessel</option></select></div>
    <div><label>Slope:</label><br><select id="xoverSlope" onchange="sendDSP()"><option value="12">12 dB/oct</option><option value="24">24 dB/oct</option><option value="48">48 dB/oct</option></select></div>
  </div>
</div>

<div id="tab_geq" class="panel">
  <label>Output PEQ 9-band · 16 Hz–20 kHz · ±15 dB · Q 0.4–12</label>
  <div id="peqContainer"></div>
</div>

<div id="tab_input" class="panel">
  <div class="row"><label>Pilih input:</label><select id="selIn" onchange="loadInputUI()"><option value="0">IN L / A</option><option value="1">IN R / B</option></select></div>
  <div class="row">
    <div><label>Gain (±12 dB):</label><br><input type="number" id="inGain" value="0" step="0.5" min="-12" max="12" onchange="sendInput()"></div>
    <div><label>Noise gate (dB):</label><br><input type="number" id="inGate" value="-50" step="1" min="-80" max="-20" onchange="sendInput()"></div>
    <div><label>Mute:</label><br><input type="checkbox" id="inMute" onchange="sendInput()"></div>
    <div><label>Invert phase:</label><br><input type="checkbox" id="inPhase" onchange="sendInput()"></div>
  </div>
</div>

<div id="tab_inputpeq" class="panel">
  <div class="row"><label>Pilih input:</label><select id="selInPEQ" onchange="loadInputPEQ()"><option value="0">IN L / A</option><option value="1">IN R / B</option></select></div>
  <label>Input PEQ 9-band · 16 Hz–20 kHz · ±15 dB · Q 0.4–12</label>
  <div id="inputPeqContainer"></div>
</div>

<div id="tab_lim" class="panel">
  <div class="row">
    <div><label>Output limiter threshold (-40..0 dB):</label><br><input type="number" id="limTh" value="0" step="0.5" min="-40" max="0" onchange="sendDSP()"></div>
    <div><label>Output ratio (1:1..20:1):</label><br><input type="number" id="limRatio" value="10" step="0.5" min="1" max="20" onchange="sendDSP()"></div>
    <div><label>Attack (ms):</label><br><input type="number" id="limAttack" value="1" step="0.05" min="0.05" max="100" onchange="sendDSP()"></div>
    <div><label>Release (ms):</label><br><input type="number" id="limRelease" value="100" step="1" min="10" max="2000" onchange="sendDSP()"></div>
    <div><label>Mute Output:</label><br><input type="checkbox" id="outMute" onchange="sendDSP()"> Mute</div>
    <div><label>Phase Invert:</label><br><input type="checkbox" id="outPhase" onchange="sendDSP()"> 180°</div>
  </div>
  <hr>
  <div class="row"><label>Pilih input:</label><select id="selInDyn" onchange="loadInputUI()"><option value="0">IN L / A</option><option value="1">IN R / B</option></select></div>
  <div class="row">
    <div><label>Input limiter threshold:</label><br><input type="number" id="inLim" value="0" step="0.5" min="-40" max="0" onchange="sendInput()"></div>
    <div><label>Input ratio:</label><br><input type="number" id="inRatio" value="10" step="0.5" min="1" max="20" onchange="sendInput()"></div>
    <div><label>Input attack (ms):</label><br><input type="number" id="inAttack" value="5" step="0.05" min="0.05" max="100" onchange="sendInput()"></div>
    <div><label>Input release (ms):</label><br><input type="number" id="inRelease" value="100" step="1" min="10" max="2000" onchange="sendInput()"></div>
  </div>
</div>

<div id="tab_system" class="panel">
  <div class="row">
    <div><label>Input mode:</label><br><select id="inputMode" onchange="sendSystem()"><option value="0">Stereo independent</option><option value="1">B = A</option><option value="2">A + B mono (-6 dB)</option></select></div>
    <div><label>Master volume (dB):</label><br><input type="number" id="masterGain" value="0" step="0.5" min="-60" max="0" onchange="sendSystem()"></div>
  </div>
  <div class="row">
    <label><input type="checkbox" id="linkInputs" onchange="sendSystem()"> Link IN L/R gain + mute</label>
    <label><input type="checkbox" id="linkOut12" onchange="sendSystem()"> Link OUT 1/2 gain + mute</label>
    <label><input type="checkbox" id="linkOut34" onchange="sendSystem()"> Link OUT 3/4 gain + mute</label>
  </div>
  <hr>
  <div class="row">
    <div><label>Copy source type:</label><br><select id="copyKind"><option value="out">Output</option><option value="in">Input</option></select></div>
    <div><label>Source channel:</label><br><select id="copySrc"></select></div>
    <div><label>Destination:</label><br><select id="copyDst"></select></div>
    <button class="btn" onclick="copyChannel()">Copy channel</button>
  </div>
</div>

</div>

<div id="tab_preset" class="panel">
  <div class="row">
    <button class="btn" onclick="setPreset(0)">P1: 2WAY ST</button>
    <button class="btn" onclick="setPreset(1)">P2: 3WAY MONO</button>
    <button class="btn" onclick="setPreset(2)">P3: 4WAY MONO</button>
    <button class="btn" onclick="setPreset(3)">P4: FLAT USER</button>
    <button class="btn" onclick="saveNVS()">Simpan preset aktif</button>
  </div>
</div>

<script>
function buildPeqControls(containerId, kind){
  let html='<div class="peq-row"><b>Band</b><b>Freq Hz</b><b>Q</b><b>Gain</b></div>';
  for(let b=0;b<9;b++){
    html += `<div class="peq-row"><b>${b+1}</b>
      <input type="number" id="${kind}Freq${b}" min="16" max="20000" step="0.5" value="${[32,64,125,250,500,1000,2000,4000,8000][b]}" aria-label="Frequency band ${b+1}" onchange="updatePeq('${kind}',${b},'freq',this.value)">
      <input type="number" id="${kind}Q${b}" min="0.4" max="12" step="0.1" value="1" aria-label="Q band ${b+1}" onchange="updatePeq('${kind}',${b},'q',this.value)">
      <input type="range" id="${kind}Gain${b}" min="-15" max="15" step="0.5" value="0" aria-label="Gain band ${b+1}" oninput="updatePeq('${kind}',${b},'g',this.value)">
    </div>`;
  }
  document.getElementById(containerId).innerHTML=html;
}
buildPeqControls('peqContainer','out');
buildPeqControls('inputPeqContainer','in');
populateCopyOptions();

function openTab(id, btn){
  document.querySelectorAll('.panel').forEach(p=>p.classList.remove('active'));
  document.querySelectorAll('.tab-btn').forEach(b=>b.classList.remove('active'));
  document.getElementById(id).classList.add('active');
  btn.classList.add('active');
}

function loadChannelUI(){
  let ch = document.getElementById('selCh').value;
  fetch('/api/state?ch='+ch).then(r=>r.json()).then(d=>{
    document.getElementById('routeSrc').value = d.src;
    document.getElementById('hpf').value = d.hpf;
    document.getElementById('lpf').value = d.lpf;
    document.getElementById('dly').value = d.dly;
    document.getElementById('outGain').value = d.gain;
    document.getElementById('limTh').value = d.lim;
    document.getElementById('outMute').checked = d.mute == 1;
    document.getElementById('outPhase').checked = d.phase == 1;
    for(let b=0; b<9; b++){
      document.getElementById('outFreq'+b).value = d.peqFreq[b];
      document.getElementById('outQ'+b).value = d.peqQ[b];
      document.getElementById('outGain'+b).value = d.peqGain[b];
    }
    document.getElementById('limRatio').value=d.ratio;
    document.getElementById('limAttack').value=d.attack;
    document.getElementById('limRelease').value=d.release;
    document.getElementById('xoverType').value=d.xoverType;
    document.getElementById('xoverSlope').value=d.xoverSlope;
  });
}

function updatePeq(kind, band, field, val){
  let ch = document.getElementById('selCh').value;
  if(kind==='in') ch=document.getElementById('selInPEQ').value;
  fetch(`/${kind==='in'?'api/input-peq':'api/peq'}?ch=${ch}&b=${band}&${field}=${encodeURIComponent(val)}`);
}

function sendDSP(){
  let ch = document.getElementById('selCh').value;
  let src = document.getElementById('routeSrc').value;
  let h = document.getElementById('hpf').value;
  let l = document.getElementById('lpf').value;
  let d = document.getElementById('dly').value;
  let g = document.getElementById('outGain').value;
  let th = document.getElementById('limTh').value;
  let mt = document.getElementById('outMute').checked ? 1 : 0;
  let ph = document.getElementById('outPhase').checked ? 1 : 0;
  let ratio=document.getElementById('limRatio').value, attack=document.getElementById('limAttack').value, release=document.getElementById('limRelease').value;
  let type=document.getElementById('xoverType').value, slope=document.getElementById('xoverSlope').value;
  fetch(`/api/out?ch=${ch}&src=${src}&hpf=${h}&lpf=${l}&dly=${d}&gain=${g}&lim=${th}&ratio=${ratio}&attack=${attack}&release=${release}&type=${type}&slope=${slope}&mute=${mt}&phase=${ph}`);
}

function syncInputSelection(ch){
  ['selIn','selInPEQ','selInDyn'].forEach(id=>document.getElementById(id).value=ch);
  loadInputUI();
}
function loadInputUI(){
  let ch=document.getElementById('selIn').value;
  fetch('/api/input-state?ch='+ch).then(r=>r.json()).then(d=>{
    document.getElementById('inGain').value=d.gain;
    document.getElementById('inGate').value=d.gate;
    document.getElementById('inMute').checked=d.mute==1;
    document.getElementById('inPhase').checked=d.phase==1;
    document.getElementById('inLim').value=d.lim;
    document.getElementById('inRatio').value=d.ratio;
    document.getElementById('inAttack').value=d.attack;
    document.getElementById('inRelease').value=d.release;
  });
  loadInputPEQ();
}
function loadInputPEQ(){
  let ch=document.getElementById('selInPEQ').value;
  fetch('/api/input-state?ch='+ch).then(r=>r.json()).then(d=>{
    for(let b=0;b<9;b++){
      document.getElementById('inFreq'+b).value=d.peqFreq[b];
      document.getElementById('inQ'+b).value=d.peqQ[b];
      document.getElementById('inGain'+b).value=d.peqGain[b];
    }
  });
}
function sendInput(){
  let ch=document.getElementById('selIn').value;
  let params=new URLSearchParams({
    ch, gain:document.getElementById('inGain').value, gate:document.getElementById('inGate').value,
    lim:document.getElementById('inLim').value, ratio:document.getElementById('inRatio').value,
    attack:document.getElementById('inAttack').value, release:document.getElementById('inRelease').value,
    mute:document.getElementById('inMute').checked?1:0, phase:document.getElementById('inPhase').checked?1:0
  });
  fetch('/api/in?'+params);
}
function sendSystem(){
  let params=new URLSearchParams({
    master:document.getElementById('masterGain').value, mode:document.getElementById('inputMode').value,
    linkIn:document.getElementById('linkInputs').checked?1:0,
    link12:document.getElementById('linkOut12').checked?1:0,
    link34:document.getElementById('linkOut34').checked?1:0
  });
  fetch('/api/system?'+params);
}
function loadSystemUI(){
  fetch('/api/system-state').then(r=>r.json()).then(d=>{
    document.getElementById('masterGain').value=d.master;
    document.getElementById('inputMode').value=d.mode;
    document.getElementById('linkInputs').checked=d.linkIn==1;
    document.getElementById('linkOut12').checked=d.link12==1;
    document.getElementById('linkOut34').checked=d.link34==1;
  });
}
function populateCopyOptions(){
  let kind=document.getElementById('copyKind').value;
  let src=document.getElementById('copySrc'), dst=document.getElementById('copyDst');
  let count=kind==='in'?2:4, label=kind==='in'?'IN':'OUT';
  src.innerHTML=''; dst.innerHTML='';
  for(let i=0;i<count;i++){
    src.add(new Option(`${label} ${i+1}`,i));
    dst.add(new Option(`${label} ${i+1}`,i));
  }
  if(kind==='out') dst.add(new Option('ALL OUTPUTS',4));
  src.value=document.getElementById('selCh').value;
}
function copyChannel(){
  let kind=document.getElementById('copyKind').value;
  let src=document.getElementById('copySrc').value, dst=document.getElementById('copyDst').value;
  if(src===dst || !confirm(`Copy ${kind.toUpperCase()} ${Number(src)+1} to ${dst==4?'all outputs':kind.toUpperCase()+' '+(Number(dst)+1)}?`)) return;
  fetch(`/api/copy?kind=${kind}&src=${src}&dst=${dst}`).then(r=>{
    if(!r.ok) throw new Error('Copy gagal');
    return r.text();
  }).then(()=>{loadChannelUI();loadInputUI();alert('Kanal berhasil disalin.');}).catch(e=>alert(e.message));
}

function setPreset(p){ fetch('/api/preset?idx='+p).then(()=>{ loadChannelUI();loadInputUI();loadSystemUI(); alert('Preset dimuat!'); }); }
function saveNVS(){
  fetch('/api/save')
    .then(r=>{ if(!r.ok) throw new Error('HTTP '+r.status); return r.text(); })
    .then(()=>alert('Preset aktif berhasil disimpan ke ESP32.'))
    .catch(e=>alert('Gagal menyimpan preset: '+e.message));
}

document.getElementById('selIn').onchange=()=>syncInputSelection(document.getElementById('selIn').value);
document.getElementById('selInPEQ').onchange=()=>syncInputSelection(document.getElementById('selInPEQ').value);
document.getElementById('selInDyn').onchange=()=>syncInputSelection(document.getElementById('selInDyn').value);
document.getElementById('copyKind').onchange=populateCopyOptions;
window.onload = ()=>{loadChannelUI();loadInputUI();loadSystemUI();};

setInterval(()=>{
  fetch('/api/meters').then(r=>r.json()).then(d=>{
    for(let i=0;i<2;i++){
      let pct = Math.max(0, Math.min(100, (d.in[i]+60)*100/60));
      document.getElementById('vu_in'+i).style.height = pct+'%';
      document.getElementById('db_in'+i).innerText = d.in[i].toFixed(0);
    }
    for(let i=0;i<4;i++){
      let pct = Math.max(0, Math.min(100, (d.out[i]+60)*100/60));
      document.getElementById('vu_out'+i).style.height = pct+'%';
      document.getElementById('db_out'+i).innerText = d.out[i].toFixed(0);
    }
  }).catch(()=>{});
}, 120);
</script></body></html>
)rawliteral";

inline float clampFloat(float value, float low, float high) {
  if (isnan(value) || isinf(value)) return low;
  return constrain(value, low, high);
}

void setupWebServer() {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  if (!WiFi.softAP("HUDA-DSP-2X4")) {
    Serial.println("WiFi AP startup failed");
  } else {
    Serial.print("WiFi AP ready at http://");
    Serial.println(WiFi.softAPIP());
  }
  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });

  server.on("/api/state", []() {
    int ch = constrain(server.arg("ch").toInt(), 0, 3);
    OutputParams &o = currentPreset.out[ch];
    char json[900];
    snprintf(json, sizeof(json),
      "{\"src\":%d,\"hpf\":%.1f,\"lpf\":%.1f,\"dly\":%.2f,\"gain\":%.1f,\"lim\":%.1f,\"ratio\":%.1f,\"attack\":%.2f,\"release\":%.1f,\"mute\":%d,\"phase\":%d,\"xoverType\":%u,\"xoverSlope\":%u,\"peqFreq\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],\"peqQ\":[%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f],\"peqGain\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}",
      o.routeSrc, o.hpfFreq, o.lpfFreq, o.delayMs, o.gainDB, o.limThreshDB, o.limiterRatio,
      o.limiterAttackMs, o.limiterReleaseMs, o.mute ? 1 : 0, o.phaseInvert ? 1 : 0, o.xoverType, o.xoverSlope,
      o.peqFreq[0], o.peqFreq[1], o.peqFreq[2], o.peqFreq[3], o.peqFreq[4], o.peqFreq[5], o.peqFreq[6], o.peqFreq[7], o.peqFreq[8],
      o.peqQ[0], o.peqQ[1], o.peqQ[2], o.peqQ[3], o.peqQ[4], o.peqQ[5], o.peqQ[6], o.peqQ[7], o.peqQ[8],
      o.peqGain[0], o.peqGain[1], o.peqGain[2], o.peqGain[3], o.peqGain[4], o.peqGain[5], o.peqGain[6], o.peqGain[7], o.peqGain[8]);
    server.send(200, "application/json", json);
  });

  server.on("/api/input-state", []() {
    int ch = constrain(server.arg("ch").toInt(), 0, 1);
    InputParams &in = currentPreset.in[ch];
    char json[700];
    snprintf(json, sizeof(json),
      "{\"gain\":%.1f,\"gate\":%.1f,\"mute\":%d,\"phase\":%d,\"lim\":%.1f,\"ratio\":%.1f,\"attack\":%.2f,\"release\":%.1f,\"peqFreq\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],\"peqQ\":[%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f],\"peqGain\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}",
      in.gainDB, in.gateThreshDB, in.mute ? 1 : 0, in.phaseInvert ? 1 : 0,
      in.limiterThreshDB, in.limiterRatio, in.limiterAttackMs, in.limiterReleaseMs,
      in.peqFreq[0], in.peqFreq[1], in.peqFreq[2], in.peqFreq[3], in.peqFreq[4], in.peqFreq[5], in.peqFreq[6], in.peqFreq[7], in.peqFreq[8],
      in.peqQ[0], in.peqQ[1], in.peqQ[2], in.peqQ[3], in.peqQ[4], in.peqQ[5], in.peqQ[6], in.peqQ[7], in.peqQ[8],
      in.peqGain[0], in.peqGain[1], in.peqGain[2], in.peqGain[3], in.peqGain[4], in.peqGain[5], in.peqGain[6], in.peqGain[7], in.peqGain[8]);
    server.send(200, "application/json", json);
  });

  server.on("/api/system-state", []() {
    char json[180];
    snprintf(json, sizeof(json),
      "{\"master\":%.1f,\"mode\":%u,\"linkIn\":%d,\"link12\":%d,\"link34\":%d,\"preset\":%u}",
      currentPreset.masterGainDB, currentPreset.inputMode, currentPreset.linkInputAB ? 1 : 0,
      currentPreset.linkOut12 ? 1 : 0, currentPreset.linkOut34 ? 1 : 0, activePresetIdx);
    server.send(200, "application/json", json);
  });

  server.on("/api/meters", []() {
    char json[160];
    snprintf(json, sizeof(json),
      "{\"in\":[%.1f,%.1f],\"out\":[%.1f,%.1f,%.1f,%.1f],\"gr\":[%.1f,%.1f,%.1f,%.1f]}",
      vuIn[0], vuIn[1], vuOut[0], vuOut[1], vuOut[2], vuOut[3],
      grOut[0], grOut[1], grOut[2], grOut[3]);
    server.send(200, "application/json", json);
  });

  server.on("/api/out", []() {
    int ch = server.arg("ch").toInt();
    if (ch >= 0 && ch < 4) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      if (server.hasArg("src"))   currentPreset.out[ch].routeSrc = constrain(server.arg("src").toInt(), 0, 2);
      if (server.hasArg("hpf"))   currentPreset.out[ch].hpfFreq = clampFloat(server.arg("hpf").toFloat(), 20.0f, 18000.0f);
      if (server.hasArg("lpf"))   currentPreset.out[ch].lpfFreq = clampFloat(server.arg("lpf").toFloat(), 40.0f, 20000.0f);
      if (server.hasArg("dly"))   currentPreset.out[ch].delayMs = clampFloat(server.arg("dly").toFloat(), 0.0f, MAX_DELAY_MS);
      if (server.hasArg("gain"))  currentPreset.out[ch].gainDB = clampFloat(server.arg("gain").toFloat(), -12.0f, 12.0f);
      if (server.hasArg("lim"))   currentPreset.out[ch].limThreshDB = clampFloat(server.arg("lim").toFloat(), -40.0f, 0.0f);
      if (server.hasArg("ratio")) currentPreset.out[ch].limiterRatio = clampFloat(server.arg("ratio").toFloat(), 1.0f, 20.0f);
      if (server.hasArg("attack")) currentPreset.out[ch].limiterAttackMs = clampFloat(server.arg("attack").toFloat(), 0.05f, 100.0f);
      if (server.hasArg("release")) currentPreset.out[ch].limiterReleaseMs = clampFloat(server.arg("release").toFloat(), 10.0f, 2000.0f);
      if (server.hasArg("type")) currentPreset.out[ch].xoverType = constrain(server.arg("type").toInt(), 0, 2);
      if (server.hasArg("slope")) {
        int slope = server.arg("slope").toInt();
        currentPreset.out[ch].xoverSlope = slope == 12 ? 12 : (slope == 48 ? 48 : 24);
      }
      if (server.hasArg("mute"))  currentPreset.out[ch].mute = server.arg("mute").toInt() != 0;
      if (server.hasArg("phase")) currentPreset.out[ch].phaseInvert = server.arg("phase").toInt() != 0;
      if ((ch < 2 && currentPreset.linkOut12) || (ch >= 2 && currentPreset.linkOut34)) {
        int linkedCh = ch ^ 1;
        if (server.hasArg("gain")) currentPreset.out[linkedCh].gainDB = currentPreset.out[ch].gainDB;
        if (server.hasArg("mute")) currentPreset.out[linkedCh].mute = currentPreset.out[ch].mute;
      }
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      updateAllDSPFilters();
      needSaveNVS = true;
      lastEditTime = millis();
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/geq", []() {
    int ch = server.arg("ch").toInt();
    int b  = server.arg("b").toInt();
    if (ch >= 0 && ch < 4 && b >= 0 && b < 9) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      currentPreset.out[ch].peqGain[b] = clampFloat(server.arg("g").toFloat(), -15.0f, 15.0f);
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      updateAllDSPFilters();
      needSaveNVS = true;
      lastEditTime = millis();
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/peq", []() {
    int ch = server.arg("ch").toInt();
    int p  = server.arg("b").toInt();
    if (ch >= 0 && ch < 4 && p >= 0 && p < 5) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      if (server.hasArg("freq")) currentPreset.out[ch].peqFreq[p] = clampFloat(server.arg("freq").toFloat(), 16.0f, 20000.0f);
      if (server.hasArg("q")) currentPreset.out[ch].peqQ[p] = clampFloat(server.arg("q").toFloat(), 0.4f, 12.0f);
      if (server.hasArg("g")) currentPreset.out[ch].peqGain[p] = clampFloat(server.arg("g").toFloat(), -15.0f, 15.0f);
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      updateAllDSPFilters();
      needSaveNVS = true;
      lastEditTime = millis();
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/in", []() {
    int ch = server.arg("ch").toInt();
    if (ch >= 0 && ch < 2) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      InputParams &in = currentPreset.in[ch];
      if (server.hasArg("gain")) in.gainDB = clampFloat(server.arg("gain").toFloat(), -12.0f, 12.0f);
      if (server.hasArg("gate")) in.gateThreshDB = clampFloat(server.arg("gate").toFloat(), -80.0f, -20.0f);
      if (server.hasArg("lim")) in.limiterThreshDB = clampFloat(server.arg("lim").toFloat(), -40.0f, 0.0f);
      if (server.hasArg("ratio")) in.limiterRatio = clampFloat(server.arg("ratio").toFloat(), 1.0f, 20.0f);
      if (server.hasArg("attack")) in.limiterAttackMs = clampFloat(server.arg("attack").toFloat(), 0.05f, 100.0f);
      if (server.hasArg("release")) in.limiterReleaseMs = clampFloat(server.arg("release").toFloat(), 10.0f, 2000.0f);
      if (server.hasArg("mute")) currentPreset.in[ch].mute = server.arg("mute").toInt() != 0;
      if (server.hasArg("phase")) currentPreset.in[ch].phaseInvert = server.arg("phase").toInt() != 0;
      if (currentPreset.linkInputAB) {
        int linkedCh = ch ^ 1;
        if (server.hasArg("gain")) currentPreset.in[linkedCh].gainDB = in.gainDB;
        if (server.hasArg("mute")) currentPreset.in[linkedCh].mute = in.mute;
      }
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      updateAllDSPFilters();
      needSaveNVS = true;
      lastEditTime = millis();
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/input-peq", []() {
    int ch = server.arg("ch").toInt();
    int band = server.arg("b").toInt();
    if (ch >= 0 && ch < 2 && band >= 0 && band < 9) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      InputParams &in = currentPreset.in[ch];
      if (server.hasArg("freq")) in.peqFreq[band] = clampFloat(server.arg("freq").toFloat(), 16.0f, 20000.0f);
      if (server.hasArg("q")) in.peqQ[band] = clampFloat(server.arg("q").toFloat(), 0.4f, 12.0f);
      if (server.hasArg("g")) in.peqGain[band] = clampFloat(server.arg("g").toFloat(), -15.0f, 15.0f);
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      updateAllDSPFilters();
      needSaveNVS = true;
      lastEditTime = millis();
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/system", []() {
    if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
    if (server.hasArg("master")) currentPreset.masterGainDB = clampFloat(server.arg("master").toFloat(), -60.0f, 0.0f);
    if (server.hasArg("mode")) currentPreset.inputMode = constrain(server.arg("mode").toInt(), 0, 2);
    if (server.hasArg("linkIn")) currentPreset.linkInputAB = server.arg("linkIn").toInt() != 0;
    if (server.hasArg("link12")) currentPreset.linkOut12 = server.arg("link12").toInt() != 0;
    if (server.hasArg("link34")) currentPreset.linkOut34 = server.arg("link34").toInt() != 0;
    if (presetMutex != NULL) xSemaphoreGive(presetMutex);
    needSaveNVS = true;
    lastEditTime = millis();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/copy", []() {
    String kind = server.arg("kind");
    int src = server.arg("src").toInt();
    int dst = server.arg("dst").toInt();
    bool valid = false;
    if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
    if (kind == "out" && src >= 0 && src < 4 && dst >= 0 && dst <= 4 && dst != src) {
      OutputParams copied = currentPreset.out[src];
      if (dst == 4) {
        for (int ch = 0; ch < 4; ch++) if (ch != src) currentPreset.out[ch] = copied;
      } else {
        currentPreset.out[dst] = copied;
      }
      valid = true;
    } else if (kind == "in" && src >= 0 && src < 2 && dst >= 0 && dst < 2 && dst != src) {
      currentPreset.in[dst] = currentPreset.in[src];
      valid = true;
    }
    if (presetMutex != NULL) xSemaphoreGive(presetMutex);
    if (valid) {
      updateAllDSPFilters();
      needSaveNVS = true;
      lastEditTime = millis();
    }
    server.send(valid ? 200 : 400, "text/plain", valid ? "COPIED" : "INVALID");
  });

  server.on("/api/preset", []() {
    if (server.hasArg("idx")) {
      if (presetMutex != NULL) xSemaphoreTake(presetMutex, portMAX_DELAY);
      activePresetIdx = (uint8_t)constrain(server.arg("idx").toInt(), 0, 3);
      if (presetMutex != NULL) xSemaphoreGive(presetMutex);
      loadPresetFromNVS(activePresetIdx);
      if (uiScreen == 0) tft.fillScreen(ST77XX_BLACK);
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/save", []() {
    savePresetToNVS(activePresetIdx);
    server.send(200, "text/plain", "SAVED");
  });

  server.begin();
  Serial.println("HTTP server listening on port 80");
}

void webServerTask(void *pvParameters) {
  while (true) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// ==========================================
// 11. SETUP & LOOP UTAMA (CORE 0)
// ==========================================
void setup() {
  Serial.begin(115200);
  presetMutex = xSemaphoreCreateMutex();

  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  encoderState = (digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT);
  attachInterrupt(digitalPinToInterrupt(ENC_CLK), isrEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT), isrEncoder, CHANGE);

  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(240, 320);
  tft.setRotation(1);
  drawBootSplash();

  prefs.begin("dlms_nvs", true);
  uint8_t storedPresetIdx = prefs.getUChar("last_idx", 0);
  activePresetIdx = (uint8_t)constrain(storedPresetIdx, 0, 3);
  prefs.end();
  loadPresetFromNVS(activePresetIdx);

  i2s_chan_config_t masterCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  masterCfg.dma_desc_num = 6;
  masterCfg.dma_frame_num = 64;
  i2s_std_config_t masterStd = {
    .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
    .slot_cfg = I2S_STD_PHILIP_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
    .gpio_cfg = {
      .mclk = (gpio_num_t)I2S_MCLK,
      .bclk = (gpio_num_t)I2S_BCLK,
      .ws = (gpio_num_t)I2S_LRCK,
      .dout = (gpio_num_t)I2S_DOUT1,
      .din = (gpio_num_t)I2S_DIN,
      .invert_flags = {0}
    }
  };
  bool masterI2SReady = i2s_new_channel(&masterCfg, &i2sTx1Chan, &i2sRxChan) == ESP_OK;
  if (masterI2SReady) {
    masterI2SReady =
      i2s_channel_init_std_mode(i2sTx1Chan, &masterStd) == ESP_OK &&
      i2s_channel_init_std_mode(i2sRxChan, &masterStd) == ESP_OK &&
      i2s_channel_enable(i2sTx1Chan) == ESP_OK &&
      i2s_channel_enable(i2sRxChan) == ESP_OK;
  }
  if (!masterI2SReady) {
    Serial.println("I2S master RX/TX initialization failed");
  }

  i2s_chan_config_t slaveCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_SLAVE);
  slaveCfg.dma_desc_num = 6;
  slaveCfg.dma_frame_num = 64;
  i2s_std_config_t slaveStd = {
    .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
    .slot_cfg = I2S_STD_PHILIP_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
    .gpio_cfg = {
      .mclk = (gpio_num_t)-1,
      .bclk = (gpio_num_t)I2S_BCLK,
      .ws = (gpio_num_t)I2S_LRCK,
      .dout = (gpio_num_t)I2S_DOUT2,
      .din = (gpio_num_t)-1,
      .invert_flags = {0}
    }
  };
  bool slaveI2SReady = i2s_new_channel(&slaveCfg, &i2sTx2Chan, NULL) == ESP_OK;
  if (slaveI2SReady) {
    slaveI2SReady =
      i2s_channel_init_std_mode(i2sTx2Chan, &slaveStd) == ESP_OK &&
      i2s_channel_enable(i2sTx2Chan) == ESP_OK;
  }
  if (!slaveI2SReady) {
    Serial.println("I2S slave TX initialization failed");
  }

  setupWebServer();

  BaseType_t webTaskCreated = xTaskCreatePinnedToCore(
    webServerTask,
    "WebServer",
    8192,
    NULL,
    tskIDLE_PRIORITY + 2,
    NULL,
    0
  );
  if (webTaskCreated != pdPASS) {
    Serial.println("HTTP server task creation failed");
  } else {
    webTaskRunning = true;
  }

  if (masterI2SReady && slaveI2SReady) {
    xTaskCreatePinnedToCore(
      audioDSPTask,
      "AudioDSP",
      16384,
      NULL,
      tskIDLE_PRIORITY + 1,
      NULL,
      1
    );
  }

  tft.fillScreen(ST77XX_BLACK);
}

void loop() {
  if (!webTaskRunning) server.handleClient();
  handleUIControls();

  static unsigned long lastUIUpdate = 0;
  if (uiScreen == 0 && (millis() - lastUIUpdate > 50)) {
    lastUIUpdate = millis();
    drawVUScreen();
  }

  if (needSaveNVS && (millis() - lastEditTime > 6000)) {
    savePresetToNVS(activePresetIdx);
  }
}

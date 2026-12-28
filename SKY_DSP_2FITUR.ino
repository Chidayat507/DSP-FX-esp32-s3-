#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <driver/i2s.h>
#include <SD.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <HTTPUpdate.h>
#include <math.h>

// Konfigurasi OTA (sesuaikan sebelum build jika dipakai)
static constexpr const char *OTA_WIFI_SSID = "NAMA_WIFI";
static constexpr const char *OTA_WIFI_PASS = "PASSWORD_WIFI";
static constexpr const char *OTA_BIN_URL   = "http://192.168.1.10:8000/firmware.bin";

// Pin I2S & Hardware
static constexpr i2s_port_t I2S_PORT = I2S_NUM_0;
static constexpr int PIN_I2S_BCLK    = 4;
static constexpr int PIN_I2S_LRCK    = 5;
static constexpr int PIN_I2S_DOUT    = 6;
static constexpr int PIN_I2S_DIN     = 7;

static constexpr int PIN_SD_CS       = 15;
static constexpr int PIN_BTN_PREV    = 12;
static constexpr int PIN_BTN_BYPASS  = 13;
static constexpr int PIN_BTN_NEXT    = 14;

static constexpr int PIN_ENC_CLK     = 16;
static constexpr int PIN_ENC_DT      = 17;
static constexpr int PIN_ENC_SW      = 18;
static constexpr int PIN_POT_LEVEL   = 1;   // ADC1_CH0

// LovyanGFX ST7789 (gunakan pin_* agar aman di v1.3.x)
class LGFX_SkyDSP : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel_instance;
  lgfx::Bus_SPI _bus_instance;

public:
  LGFX_SkyDSP() {
    {
      auto cfg = _bus_instance.config();
      cfg.spi_host    = SPI2_HOST;
      cfg.spi_mode    = 0;
      cfg.freq_write  = 40000000;
      cfg.freq_read   = 16000000;
      cfg.spi_3wire   = true;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk    = 10;
      cfg.pin_mosi    = 11;
      cfg.pin_miso    = -1;
      cfg.pin_dc      = -1;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }
    {
      auto cfg = _panel_instance.config();
      cfg.pin_cs       = 9;
      cfg.pin_rst      = 8;
      cfg.pin_busy     = -1;
      cfg.panel_width  = 240;
      cfg.panel_height = 320;
      cfg.offset_x     = 0;
      cfg.offset_y     = 0;
      cfg.readable     = false;
      cfg.invert       = false;
      cfg.rgb_order    = false;
      cfg.dlen_16bit   = false;
      cfg.bus_shared   = false;
      _panel_instance.config(cfg);
    }
    setPanel(&_panel_instance);
  }
};

LGFX_SkyDSP tft;

enum ScreenId {
  SCR_HOME = 0,
  SCR_GUITAR_FX,
  SCR_DLMS,
  SCR_KTV,
  SCR_SETTING,
  SCR_FILES,
  SCR_GALERI,
  SCR_VIDEO
};

enum SimAnimMode { SIM_OFF = 0, SIM_WAVE_VU, SIM_AUTO_SCAN };
enum FxSubTab    { FX_PRESET = 0, FX_COMP, FX_GATE, FX_TONE, FX_EQ };
enum DlmsSubTab  { DLMS_HT = 0, DLMS_EQ, DLMS_XO, DLMS_SUB, DLMS_TONE, DLMS_ATMOS };
enum KtvSubTab   { KTV_PRESET = 0, KTV_FX, KTV_TONE };
enum AtmosMode   { ATMOS_MOVIE = 0, ATMOS_MUSIC, ATMOS_GAME, ATMOS_LIVE };

struct GuitarPreset {
  char name[20];
  float drive;
  float tone;
  float comp;
  float gateThresh;
  float delayMix;
  float eqLow, eqMid, eqHigh;
};

struct KtvPresetData {
  char name[12];
  int reverbPct;
  int echoPct;
  int echoMs;
  int ktvLevel;
  int highDb;
  int midDb;
  int lowDb;
};

struct UltraState {
  static constexpr int TOTAL_PRESETS = 50;
  static constexpr int TOTAL_KTV     = 4;
  static constexpr int SAMPLE_RATE   = 48000;
  static constexpr int DMA_FRAMES    = 256;
  static constexpr int HOME_ITEMS    = 7;

  ScreenId screen   = SCR_HOME;
  int homeCursor    = 0;
  bool encEditMode  = false;
  int subParamIdx   = 0;
  int settingCursor = 0;
  bool otaArmed     = false;

  SimAnimMode simMode   = SIM_WAVE_VU;
  uint32_t lastSimTick  = 0;
  uint32_t lastScanTick = 0;
  int animPhase         = 0;

  // Guitar FX
  FxSubTab fxTab    = FX_PRESET;
  int presetIdx     = 0;
  int presetPage    = 0;

  // DLMS
  DlmsSubTab dlmsTab  = DLMS_XO;
  AtmosMode atmosMode = ATMOS_MOVIE;
  int xoFreq = 110, xoSlope = 24, xoLpf = 55, xoHpf = 68;
  int subCutoff = 72, subGain = 68, subPhase = 60;
  int atmosSurr = 65, atmosHeight = 60, atmosLevel = 70;

  // KTV Mode
  KtvSubTab ktvTab  = KTV_PRESET;
  int ktvPresetIdx  = 2; // default: KTV
  int ktvReverb     = 48; // 0..100 %
  int ktvEcho       = 36; // 0..100 %
  int ktvEchoMs     = 220;// 80..450 ms
  int ktvLevel      = 80; // 0..100 %
  int ktvHigh       = 3;  // -12..+12 dB
  int ktvMid        = 1;  // -12..+12 dB
  int ktvLow        = 2;  // -12..+12 dB

  int levelPct = 66;
  bool bypass  = false;
  bool sdReady = false;
  bool dirtyUI = true;
  char statusMsg[28] = "READY";

  GuitarPreset presets[TOTAL_PRESETS];
  KtvPresetData ktvPresets[TOTAL_KTV] = {
    {"Pop",    32, 24, 180, 78,  3,  1,  2},
    {"Studio", 20, 14, 140, 82,  2,  0,  1},
    {"KTV",    55, 42, 240, 85,  4,  2,  3},
    {"Pro",    40, 28, 200, 88,  3,  2,  2}
  };

  float lpL = 0.0f, lpR = 0.0f;
  float toneLowL = 0.0f, toneLowR = 0.0f;
  float toneHighL = 0.0f, toneHighR = 0.0f;
  float revStateL = 0.0f, revStateR = 0.0f;
  float gateEnv = 0.0f;

  int16_t dlyL[24000] = {0};
  int16_t dlyR[24000] = {0};
  int dlyIdx = 0;
  int dlyLen = 14400;

  void applyKtvPreset(int idx) {
    ktvPresetIdx = (idx + TOTAL_KTV) % TOTAL_KTV;
    const KtvPresetData &kp = ktvPresets[ktvPresetIdx];
    ktvReverb = kp.reverbPct;
    ktvEcho   = kp.echoPct;
    ktvEchoMs = kp.echoMs;
    ktvLevel  = kp.ktvLevel;
    ktvHigh   = kp.highDb;
    ktvMid    = kp.midDb;
    ktvLow    = kp.lowDb;
  }

  void initPresets() {
    static const char *baseNames[6] = {
      "Clean Spark", "Jazz Warm", "Blues Drive", "Tube Crunch", "Plexi 70s", "Solo Boost"
    };
    for (int i = 0; i < TOTAL_PRESETS; i++) {
      snprintf(presets[i].name, sizeof(presets[i].name), "%s", baseNames[i % 6]);
      presets[i].drive      = 1.1f + (i % 10) * 0.7f;
      presets[i].tone       = 0.55f;
      presets[i].comp       = 0.35f;
      presets[i].gateThresh = 0.008f;
      presets[i].delayMix   = (i % 4 == 0) ? 0.22f : 0.10f;
      presets[i].eqLow      = 0.0f;
      presets[i].eqMid      = 0.0f;
      presets[i].eqHigh     = 0.0f;
    }
    applyKtvPreset(2);
  }

  bool initSD() {
    sdReady = SD.begin(PIN_SD_CS);
    if (!sdReady) return false;
    if (!SD.exists("/skydsp")) SD.mkdir("/skydsp");
    File f = SD.open("/skydsp/presets_ultra.bin", FILE_READ);
    if (f) {
      if (f.size() == sizeof(presets)) {
        f.read(reinterpret_cast<uint8_t*>(presets), sizeof(presets));
      }
      f.close();
    }
    return true;
  }

  bool savePresets() {
    if (!sdReady) return false;
    File f = SD.open("/skydsp/presets_ultra.bin", FILE_WRITE);
    if (!f) return false;
    size_t w = f.write(reinterpret_cast<uint8_t*>(presets), sizeof(presets));
    f.close();
    return w == sizeof(presets);
  }

  void processBlock(int32_t *rx, int32_t *tx, size_t frames) {
    const float masterVol = levelPct / 100.0f;

    if (screen == SCR_KTV) {
      const float kVol     = masterVol * (ktvLevel / 100.0f);
      const float gLow     = powf(10.0f, ktvLow / 20.0f);
      const float gMid     = powf(10.0f, ktvMid / 20.0f);
      const float gHigh    = powf(10.0f, ktvHigh / 20.0f);
      const float echoMix  = (ktvEcho / 100.0f) * 0.55f;
      const float revMix   = (ktvReverb / 100.0f) * 0.45f;
      int ktvDelaySamples  = constrain((SAMPLE_RATE * ktvEchoMs) / 1000, 1200, 23500);

      for (size_t i = 0; i < frames; i++) {
        float inL = (rx[i * 2]     >> 8) / 8388608.0f;
        float inR = (rx[i * 2 + 1] >> 8) / 8388608.0f;

        if (bypass) {
          tx[i * 2]     = (int32_t)(inL * masterVol * 8388607.0f) << 8;
          tx[i * 2 + 1] = (int32_t)(inR * masterVol * 8388607.0f) << 8;
          continue;
        }

        // 3-Band Tone Control (Low / Mid / High)
        toneLowL  += 0.035f * (inL - toneLowL);
        toneLowR  += 0.035f * (inR - toneLowR);
        toneHighL += 0.35f  * (inL - toneHighL);
        toneHighR += 0.35f  * (inR - toneHighR);

        float hiL  = inL - toneHighL;
        float hiR  = inR - toneHighR;
        float midL = toneHighL - toneLowL;
        float midR = toneHighR - toneLowR;

        float eqL = toneLowL * gLow + midL * gMid + hiL * gHigh;
        float eqR = toneLowR * gLow + midR * gMid + hiR * gHigh;

        // Echo + Reverb
        float echoL = dlyL[dlyIdx] / 32768.0f;
        float echoR = dlyR[dlyIdx] / 32768.0f;
        revStateL = revStateL * 0.88f + (eqL + echoR * 0.5f) * 0.12f;
        revStateR = revStateR * 0.88f + (eqR + echoL * 0.5f) * 0.12f;

        dlyL[dlyIdx] = (int16_t)(fmaxf(-1.0f, fminf(1.0f, eqL + echoL * 0.38f)) * 32767.0f);
        dlyR[dlyIdx] = (int16_t)(fmaxf(-1.0f, fminf(1.0f, eqR + echoR * 0.38f)) * 32767.0f);
        if (++dlyIdx >= ktvDelaySamples) dlyIdx = 0;

        float outL = (eqL + echoL * echoMix + revStateL * revMix) * kVol;
        float outR = (eqR + echoR * echoMix + revStateR * revMix) * kVol;

        tx[i * 2]     = (int32_t)(fmaxf(-1.0f, fminf(1.0f, outL)) * 8388607.0f) << 8;
        tx[i * 2 + 1] = (int32_t)(fmaxf(-1.0f, fminf(1.0f, outR)) * 8388607.0f) << 8;
      }
      return;
    }

    // Mode Guitar FX / DLMS
    const GuitarPreset &p = presets[presetIdx];
    const float alpha = 0.08f + p.tone * 0.72f;
    const float atmosScale = (atmosMode == ATMOS_MOVIE) ? 1.08f :
                             (atmosMode == ATMOS_LIVE)  ? 1.04f : 1.00f;

    for (size_t i = 0; i < frames; i++) {
      float inL = (rx[i * 2]     >> 8) / 8388608.0f;
      float inR = (rx[i * 2 + 1] >> 8) / 8388608.0f;

      if (bypass) {
        tx[i * 2]     = (int32_t)(inL * masterVol * 8388607.0f) << 8;
        tx[i * 2 + 1] = (int32_t)(inR * masterVol * 8388607.0f) << 8;
        continue;
      }

      float peak = fmaxf(fabsf(inL), fabsf(inR));
      gateEnv = (peak > p.gateThresh) ? (gateEnv * 0.85f + peak * 0.15f) : (gateEnv * 0.995f);
      float gateGain = (gateEnv < p.gateThresh) ? 0.0f : 1.0f;

      float compGain = 1.0f / (1.0f + p.comp * peak * 2.5f);
      float dL = tanhf(inL * gateGain * compGain * p.drive);
      float dR = tanhf(inR * gateGain * compGain * p.drive);

      lpL += alpha * (dL - lpL);
      lpR += alpha * (dR - lpR);

      float echoL = dlyL[dlyIdx] / 32768.0f;
      float echoR = dlyR[dlyIdx] / 32768.0f;

      dlyL[dlyIdx] = (int16_t)(fmaxf(-1.0f, fminf(1.0f, lpL + echoL * 0.35f)) * 32767.0f);
      dlyR[dlyIdx] = (int16_t)(fmaxf(-1.0f, fminf(1.0f, lpR + echoR * 0.35f)) * 32767.0f);
      if (++dlyIdx >= dlyLen) dlyIdx = 0;

      float outL = (lpL + echoL * p.delayMix) * masterVol * atmosScale;
      float outR = (lpR + echoR * p.delayMix) * masterVol * atmosScale;

      tx[i * 2]     = (int32_t)(fmaxf(-1.0f, fminf(1.0f, outL)) * 8388607.0f) << 8;
      tx[i * 2 + 1] = (int32_t)(fmaxf(-1.0f, fminf(1.0f, outR)) * 8388607.0f) << 8;
    }
  }
};

UltraState dsp;
int32_t rxBuf[UltraState::DMA_FRAMES * 2];
int32_t txBuf[UltraState::DMA_FRAMES * 2];

void initI2S() {
  i2s_config_t cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX),
    .sample_rate = UltraState::SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 4,
    .dma_buf_len = UltraState::DMA_FRAMES,
    .use_apll = false,
    .tx_desc_auto_clear = true,
    .fixed_mclk = 0
  };
  i2s_pin_config_t pins = {
    .bck_io_num = PIN_I2S_BCLK,
    .ws_io_num = PIN_I2S_LRCK,
    .data_out_num = PIN_I2S_DOUT,
    .data_in_num = PIN_I2S_DIN
  };
  i2s_driver_install(I2S_PORT, &cfg, 0, nullptr);
  i2s_set_pin(I2S_PORT, &pins);
}

void drawBootSplash() {
  tft.fillScreen(TFT_BLACK);
  for (int r = 12; r <= 72; r += 12) {
    tft.drawCircle(160, 102, r, (r % 24 == 0) ? TFT_ORANGE : 0x2945);
    delay(40);
  }
  tft.fillRoundRect(42, 74, 236, 68, 8, 0x1082);
  tft.drawRoundRect(42, 74, 236, 68, 8, TFT_ORANGE);
  tft.setTextColor(TFT_ORANGE, 0x1082);
  tft.setTextSize(2);
  tft.setCursor(62, 88);
  tft.print("SKY DSP ULTRA");
  tft.setTextColor(TFT_WHITE, 0x1082);
  tft.setTextSize(1);
  tft.setCursor(74, 118);
  tft.printf("11x40x5 cm • %s", dsp.sdReady ? "SD OK" : "NO SD");

  for (int w = 0; w <= 236; w += 12) {
    tft.fillRoundRect(42, 160, w, 8, 3, TFT_ORANGE);
    delay(22);
  }
  delay(220);
}

void drawOtaProgress(const char *stage, int pct) {
  tft.fillRect(10, 165, 300, 38, TFT_BLACK);
  tft.drawRoundRect(10, 165, 300, 38, 4, TFT_ORANGE);
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(16, 172);
  tft.printf("OTA: %s (%d%%)", stage, constrain(pct, 0, 100));

  int clamped = constrain(pct, 0, 100);
  int barW = (284 * clamped) / 100;
  tft.fillRoundRect(18, 187, 284, 9, 2, 0x18E3);
  if (barW > 0) tft.fillRoundRect(18, 187, barW, 9, 2, TFT_ORANGE);
}

void triggerOtaFromScreen() {
  drawOtaProgress("WIFI INIT", 5);
  WiFi.mode(WIFI_STA);
  WiFi.begin(OTA_WIFI_SSID, OTA_WIFI_PASS);

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    int p = 5 + (int)(((millis() - t0) * 20) / 15000);
    drawOtaProgress("WIFI WAIT", p);
    delay(250);
  }
  if (WiFi.status() != WL_CONNECTED) {
    snprintf(dsp.statusMsg, sizeof(dsp.statusMsg), "WIFI FAIL");
    drawOtaProgress("WIFI FAIL", 0);
    return;
  }

  WiFiClient client;
  httpUpdate.rebootOnUpdate(true);
  httpUpdate.onProgress([](int cur, int total) {
    int pct = (total > 0) ? (cur * 100) / total : 0;
    drawOtaProgress("FLASHING", pct);
  });

  drawOtaProgress("DOWNLOAD", 30);
  tHttpUpdateResult ret = httpUpdate.update(client, OTA_BIN_URL);
  if (ret != HTTP_UPDATE_OK) {
    snprintf(dsp.statusMsg, sizeof(dsp.statusMsg), "OTA ERR %d", (int)ret);
    drawOtaProgress(dsp.statusMsg, 0);
  }
}

void drawHeader(const char *subTitle, const char *rightTag) {
  tft.fillScreen(TFT_BLACK);
  uint16_t modeCol = dsp.encEditMode ? TFT_ORANGE : TFT_CYAN;
  tft.fillRoundRect(8, 7, 54, 14, 3, modeCol);
  tft.setTextSize(1);
  tft.setTextColor(TFT_BLACK, modeCol);
  tft.setCursor(13, 10);
  tft.print(dsp.encEditMode ? "ENC:EDIT" : "ENC:NAV ");

  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(184, 11);
  tft.printf("%s VOL %d%%", dsp.bypass ? "BYPASS" : "DSP ON", dsp.levelPct);

  tft.setTextColor(TFT_ORANGE, TFT_BLACK);
  tft.setCursor(10, 28);
  tft.print(subTitle);
  tft.setCursor(200, 28);
  tft.print(rightTag);
}

void drawFooter() {
  tft.drawRect(10, 212, 56, 20, TFT_DARKGREY);
  tft.drawRect(130, 212, 62, 20, TFT_ORANGE);
  tft.drawRect(254, 212, 56, 20, TFT_DARKGREY);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(1);
  tft.setCursor(26, 218); tft.print("PREV");
  tft.setCursor(142, 218); tft.print("BYPASS");
  tft.setCursor(270, 218); tft.print("NEXT");
}

void drawSimWaveBar(int phase) {
  const int baseY = 196;
  tft.fillRect(10, 178, 300, 28, TFT_BLACK);
  float amp = (dsp.bypass ? 0.25f : 0.95f) * (dsp.levelPct / 100.0f);
  int barL = (int)(fabsf(sinf(phase * 0.22f)) * 120 * amp);
  int barR = (int)(fabsf(cosf(phase * 0.19f)) * 120 * amp);
  tft.fillRoundRect(10, 180, barL, 6, 2, TFT_ORANGE);
  tft.fillRoundRect(10, 190, barR, 6, 2, TFT_CYAN);

  for (int x = 140; x < 306; x += 6) {
    float v = sinf((x + phase * 8) * 0.08f) * 8.0f * amp;
    int y = baseY - (int)v;
    tft.drawPixel(x, y, TFT_ORANGE);
    tft.drawPixel(x, y + 1, TFT_ORANGE);
  }
}

void drawUI() {
  if (dsp.screen == SCR_HOME) {
    drawHeader("DESKTOP • ULTRA", dsp.sdReady ? "SD OK" : "NO SD");
    static const char *tiles[UltraState::HOME_ITEMS] = {
      "Guitar FX", "DLMS", "KTV", "Setting", "Files", "Galeri", "Video"
    };
    // 4 tile baris atas + 3 tile baris bawah
    for (int i = 0; i < UltraState::HOME_ITEMS; i++) {
      int row = (i < 4) ? 0 : 1;
      int col = (i < 4) ? i : (i - 4);
      int w   = (row == 0) ? 72 : 96;
      int gap = (row == 0) ? 76 : 104;
      int x   = 10 + col * gap;
      int y   = 46 + row * 62;
      uint16_t border = (dsp.homeCursor == i) ? TFT_CYAN : TFT_DARKGREY;
      tft.fillRoundRect(x, y, w, 54, 6, 0x1082);
      tft.drawRoundRect(x, y, w, 54, 6, border);
      tft.setTextColor(TFT_WHITE, 0x1082);
      tft.setTextSize(1);
      tft.setCursor(x + 8, y + 24);
      tft.print(tiles[i]);
    }
  } else if (dsp.screen == SCR_GUITAR_FX) {
    GuitarPreset &p = dsp.presets[dsp.presetIdx];
    char sub[32];
    snprintf(sub, sizeof(sub), "FX • P%02d", dsp.presetIdx + 1);
    drawHeader(sub, p.name);

    static const char *tabs[5] = {"50 Preset", "Comp", "Gate", "Tone", "EQ"};
    for (int t = 0; t < 5; t++) {
      int x = 10 + t * 61;
      uint16_t bg = (dsp.fxTab == t) ? TFT_ORANGE : 0x18E3;
      tft.fillRoundRect(x, 42, 57, 16, 3, bg);
      tft.setTextColor(TFT_WHITE, bg);
      tft.setCursor(x + 6, 46);
      tft.print(tabs[t]);
    }

    if (dsp.fxTab == FX_PRESET) {
      int start = dsp.presetPage * 25;
      for (int r = 0; r < 4; r++) {
        int idx = start + r;
        if (idx >= UltraState::TOTAL_PRESETS) break;
        int y = 65 + r * 26;
        uint16_t col = (idx == dsp.presetIdx) ? TFT_ORANGE : TFT_DARKGREY;
        tft.drawRoundRect(10, y, 300, 22, 4, col);
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.setCursor(18, y + 7);
        tft.printf("%02d. %s", idx + 1, dsp.presets[idx].name);
      }
    } else {
      const char *pNames[3] = {"Drive / Comp", "Gate / Tone", "Delay / EQ"};
      float pVals[3] = {
        (dsp.fxTab == FX_COMP) ? p.comp * 100.0f : p.drive * 10.0f,
        (dsp.fxTab == FX_GATE) ? p.gateThresh * 1000.0f : p.tone * 100.0f,
        (dsp.fxTab == FX_EQ)   ? p.eqMid : p.delayMix * 100.0f
      };
      for (int k = 0; k < 3; k++) {
        int x = 12 + k * 102;
        uint16_t bCol = (dsp.subParamIdx == k) ? (dsp.encEditMode ? TFT_ORANGE : TFT_CYAN) : TFT_DARKGREY;
        tft.drawRoundRect(x, 68, 94, 96, 6, bCol);
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.setCursor(x + 8, 80);
        tft.print(pNames[k]);
        tft.setTextSize(2);
        tft.setTextColor(bCol, TFT_BLACK);
        tft.setCursor(x + 14, 114);
        tft.printf("%.1f", pVals[k]);
        tft.setTextSize(1);
      }
    }
  } else if (dsp.screen == SCR_DLMS) {
    drawHeader("DLMS • ATMOS", "7.1 HIFI");
    static const char *tabs[6] = {"Home T.", "EQ&Pre", "X-Over", "Sub", "Tone", "Atmos"};
    for (int t = 0; t < 6; t++) {
      int x = 10 + t * 51;
      uint16_t bg = (dsp.dlmsTab == t) ? TFT_ORANGE : 0x18E3;
      tft.fillRoundRect(x, 42, 47, 16, 3, bg);
      tft.setTextColor(TFT_WHITE, bg);
      tft.setCursor(x + 4, 46);
      tft.print(tabs[t]);
    }

    const char *labels[3] = {"XO / Cut / Surr", "Slope / Gain / H", "LPF / Phase / Lvl"};
    int vals[3] = {
      (dsp.dlmsTab == DLMS_SUB) ? dsp.subCutoff : (dsp.dlmsTab == DLMS_ATMOS) ? dsp.atmosSurr : dsp.xoFreq,
      (dsp.dlmsTab == DLMS_SUB) ? dsp.subGain   : (dsp.dlmsTab == DLMS_ATMOS) ? dsp.atmosHeight : dsp.xoSlope,
      (dsp.dlmsTab == DLMS_SUB) ? dsp.subPhase  : (dsp.dlmsTab == DLMS_ATMOS) ? dsp.atmosLevel : dsp.xoLpf
    };
    for (int k = 0; k < 3; k++) {
      int x = 12 + k * 102;
      uint16_t bCol = (dsp.subParamIdx == k) ? (dsp.encEditMode ? TFT_ORANGE : TFT_CYAN) : TFT_DARKGREY;
      tft.drawRoundRect(x, 68, 94, 96, 6, bCol);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
      tft.setCursor(x + 6, 80);
      tft.print(labels[k]);
      tft.setTextSize(2);
      tft.setTextColor(bCol, TFT_BLACK);
      tft.setCursor(x + 18, 114);
      tft.printf("%d", vals[k]);
      tft.setTextSize(1);
    }
  } else if (dsp.screen == SCR_KTV) {
    char sub[32];
    snprintf(sub, sizeof(sub), "KTV • %s", dsp.ktvPresets[dsp.ktvPresetIdx].name);
    drawHeader(sub, "VOCAL DSP");

    static const char *tabs[3] = {"Preset (4)", "Reverb & Echo", "Tone Control"};
    for (int t = 0; t < 3; t++) {
      int x = 10 + t * 102;
      uint16_t bg = (dsp.ktvTab == t) ? TFT_ORANGE : 0x18E3;
      tft.fillRoundRect(x, 42, 96, 16, 3, bg);
      tft.setTextColor(TFT_WHITE, bg);
      tft.setCursor(x + 8, 46);
      tft.print(tabs[t]);
    }

    if (dsp.ktvTab == KTV_PRESET) {
      for (int i = 0; i < UltraState::TOTAL_KTV; i++) {
        int col = i % 2;
        int row = i / 2;
        int x = 12 + col * 152;
        int y = 68 + row * 50;
        bool active = (dsp.ktvPresetIdx == i);
        uint16_t border = active ? TFT_ORANGE : TFT_DARKGREY;
        tft.fillRoundRect(x, y, 144, 42, 6, active ? 0x2104 : 0x1082);
        tft.drawRoundRect(x, y, 144, 42, 6, border);
        tft.setTextColor(active ? TFT_ORANGE : TFT_WHITE, active ? 0x2104 : 0x1082);
        tft.setTextSize(1);
        tft.setCursor(x + 12, y + 10);
        tft.printf("%d. %s", i + 1, dsp.ktvPresets[i].name);
        tft.setTextColor(TFT_LIGHTGREY, active ? 0x2104 : 0x1082);
        tft.setCursor(x + 12, y + 25);
        tft.printf("Rev:%d%% Ech:%d%%", dsp.ktvPresets[i].reverbPct, dsp.ktvPresets[i].echoPct);
      }
    } else if (dsp.ktvTab == KTV_FX) {
      const char *names[3] = {"Reverb (%)", "Echo (%)", "Echo Time (ms)"};
      int vals[3] = {dsp.ktvReverb, dsp.ktvEcho, dsp.ktvEchoMs};
      for (int k = 0; k < 3; k++) {
        int x = 12 + k * 102;
        uint16_t bCol = (dsp.subParamIdx == k) ? (dsp.encEditMode ? TFT_ORANGE : TFT_CYAN) : TFT_DARKGREY;
        tft.drawRoundRect(x, 68, 94, 96, 6, bCol);
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.setCursor(x + 8, 80);
        tft.print(names[k]);
        tft.setTextSize(2);
        tft.setTextColor(bCol, TFT_BLACK);
        tft.setCursor(x + 16, 114);
        tft.printf("%d", vals[k]);
        tft.setTextSize(1);
      }
    } else {
      // Tone Control: Level, High, Mid, Low (4 kotak)
      const char *tNames[4] = {"LEVEL", "HIGH", "MID", "LOW"};
      int tVals[4] = {dsp.ktvLevel, dsp.ktvHigh, dsp.ktvMid, dsp.ktvLow};
      for (int k = 0; k < 4; k++) {
        int x = 10 + k * 76;
        uint16_t bCol = (dsp.subParamIdx == k) ? (dsp.encEditMode ? TFT_ORANGE : TFT_CYAN) : TFT_DARKGREY;
        tft.drawRoundRect(x, 68, 70, 96, 6, bCol);
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.setCursor(x + 14, 80);
        tft.print(tNames[k]);
        tft.setTextSize(2);
        tft.setTextColor(bCol, TFT_BLACK);
        tft.setCursor(x + 12, 114);
        if (k == 0) tft.printf("%d%%", tVals[k]);
        else tft.printf("%+d", tVals[k]);
        tft.setTextSize(1);
      }
    }
  } else if (dsp.screen == SCR_SETTING) {
    const char *simName = (dsp.simMode == SIM_OFF) ? "OFF" :
                          (dsp.simMode == SIM_WAVE_VU) ? "WAVE+VU" : "AUTO-SCAN";
    drawHeader("SETTING / SYSTEM", dsp.statusMsg);
    const char *items[4] = {
      "Animasi Layar",
      "Simpan Preset ke SD",
      "Putar Ulang Boot Splash",
      "HTTP OTA Update (2x klik)"
    };
    for (int i = 0; i < 4; i++) {
      int y = 48 + i * 28;
      uint16_t col = (dsp.settingCursor == i) ? TFT_ORANGE : TFT_DARKGREY;
      tft.drawRoundRect(10, y, 300, 24, 4, col);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
      tft.setCursor(16, y + 8);
      if (i == 0) tft.printf("%s: %s", items[i], simName);
      else if (i == 3 && dsp.otaArmed) tft.print("OTA ARMED -> Klik lagi!");
      else tft.print(items[i]);
    }
  } else {
    const char *label = (dsp.screen == SCR_FILES)  ? "SD FILES" :
                        (dsp.screen == SCR_GALERI) ? "GALERI" : "VIDEO";
    drawHeader(label, dsp.sdReady ? "SD READY" : "NO CARD");
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setCursor(16, 84);
    tft.printf("Modul %s siap (tahan ENC untuk HOME).", label);
  }

  drawSimWaveBar(dsp.animPhase);
  drawFooter();
  dsp.dirtyUI = false;
}

void audioTask(void *pv) {
  (void)pv;
  size_t rBytes = 0, wBytes = 0;
  while (true) {
    if (i2s_read(I2S_PORT, rxBuf, sizeof(rxBuf), &rBytes, portMAX_DELAY) == ESP_OK && rBytes > 0) {
      size_t frames = rBytes / (sizeof(int32_t) * 2);
      dsp.processBlock(rxBuf, txBuf, frames);
      i2s_write(I2S_PORT, txBuf, frames * sizeof(int32_t) * 2, &wBytes, portMAX_DELAY);
    }
  }
}

void adjustActiveParam(int dir) {
  if (dsp.screen == SCR_GUITAR_FX) {
    GuitarPreset &p = dsp.presets[dsp.presetIdx];
    if (dsp.fxTab == FX_PRESET) {
      dsp.presetIdx = (dsp.presetIdx + dir + UltraState::TOTAL_PRESETS) % UltraState::TOTAL_PRESETS;
      dsp.presetPage = dsp.presetIdx / 25;
    } else if (dsp.subParamIdx == 0) {
      if (dsp.fxTab == FX_COMP) p.comp = constrain(p.comp + dir * 0.05f, 0.0f, 1.0f);
      else p.drive = constrain(p.drive + dir * 0.3f, 1.0f, 10.0f);
    } else if (dsp.subParamIdx == 1) {
      if (dsp.fxTab == FX_GATE) p.gateThresh = constrain(p.gateThresh + dir * 0.002f, 0.0f, 0.05f);
      else p.tone = constrain(p.tone + dir * 0.05f, 0.05f, 1.0f);
    } else {
      if (dsp.fxTab == FX_EQ) p.eqMid = constrain(p.eqMid + dir * 1.0f, -12.0f, 12.0f);
      else p.delayMix = constrain(p.delayMix + dir * 0.04f, 0.0f, 0.8f);
    }
  } else if (dsp.screen == SCR_DLMS) {
    if (dsp.dlmsTab == DLMS_SUB) {
      if (dsp.subParamIdx == 0) dsp.subCutoff = constrain(dsp.subCutoff + dir * 5, 30, 200);
      else if (dsp.subParamIdx == 1) dsp.subGain = constrain(dsp.subGain + dir * 2, 0, 100);
      else dsp.subPhase = (dsp.subPhase + dir * 15 + 360) % 360;
    } else if (dsp.dlmsTab == DLMS_ATMOS) {
      if (dsp.subParamIdx == 0) dsp.atmosSurr = constrain(dsp.atmosSurr + dir * 5, 0, 100);
      else if (dsp.subParamIdx == 1) dsp.atmosHeight = constrain(dsp.atmosHeight + dir * 5, 0, 100);
      else dsp.atmosLevel = constrain(dsp.atmosLevel + dir * 5, 0, 100);
    } else {
      if (dsp.subParamIdx == 0) dsp.xoFreq = constrain(dsp.xoFreq + dir * 5, 40, 500);
      else if (dsp.subParamIdx == 1) dsp.xoSlope = constrain(dsp.xoSlope + dir * 6, 12, 48);
      else dsp.xoLpf = constrain(dsp.xoLpf + dir * 5, 20, 200);
    }
  } else if (dsp.screen == SCR_KTV) {
    if (dsp.ktvTab == KTV_PRESET) {
      dsp.applyKtvPreset(dsp.ktvPresetIdx + dir);
    } else if (dsp.ktvTab == KTV_FX) {
      if (dsp.subParamIdx == 0) dsp.ktvReverb = constrain(dsp.ktvReverb + dir * 3, 0, 100);
      else if (dsp.subParamIdx == 1) dsp.ktvEcho = constrain(dsp.ktvEcho + dir * 3, 0, 100);
      else dsp.ktvEchoMs = constrain(dsp.ktvEchoMs + dir * 10, 80, 450);
    } else {
      if (dsp.subParamIdx == 0) dsp.ktvLevel = constrain(dsp.ktvLevel + dir * 2, 0, 100);
      else if (dsp.subParamIdx == 1) dsp.ktvHigh = constrain(dsp.ktvHigh + dir, -12, 12);
      else if (dsp.subParamIdx == 2) dsp.ktvMid = constrain(dsp.ktvMid + dir, -12, 12);
      else dsp.ktvLow = constrain(dsp.ktvLow + dir, -12, 12);
    }
  }
  dsp.dirtyUI = true;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BTN_PREV, INPUT_PULLUP);
  pinMode(PIN_BTN_BYPASS, INPUT_PULLUP);
  pinMode(PIN_BTN_NEXT, INPUT_PULLUP);
  pinMode(PIN_ENC_CLK, INPUT_PULLUP);
  pinMode(PIN_ENC_DT, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);

  dsp.initPresets();
  dsp.initSD();

  tft.init();
  tft.setRotation(1);
  drawBootSplash();
  initI2S();
  drawUI();

  xTaskCreatePinnedToCore(audioTask, "AudioTask", 8192, nullptr, 3, nullptr, 1);
}

void loop() {
  static uint32_t lastDeb = 0;
  static uint32_t swDownAt = 0;
  static bool swHandledLong = false;
  static int lastClk = HIGH;
  static float potSmooth = -1.0f;
  uint32_t now = millis();

  // Pot LEVEL (ADC + EMA smoothing)
  int rawPot = analogRead(PIN_POT_LEVEL);
  if (potSmooth < 0.0f) potSmooth = (float)rawPot;
  potSmooth = potSmooth * 0.85f + rawPot * 0.15f;
  int newLvl = map(constrain((int)potSmooth, 0, 4095), 0, 4095, 0, 100);
  if (abs(newLvl - dsp.levelPct) >= 2) {
    dsp.levelPct = newLvl;
    dsp.dirtyUI = true;
  }

  // Rotary Encoder Putar
  int clk = digitalRead(PIN_ENC_CLK);
  if (clk != lastClk && clk == LOW) {
    int dir = (digitalRead(PIN_ENC_DT) != clk) ? 1 : -1;
    dsp.otaArmed = false;
    if (dsp.screen == SCR_HOME) {
      dsp.homeCursor = (dsp.homeCursor + dir + UltraState::HOME_ITEMS) % UltraState::HOME_ITEMS;
    } else if (dsp.screen == SCR_SETTING) {
      dsp.settingCursor = (dsp.settingCursor + dir + 4) % 4;
    } else if (dsp.encEditMode) {
      adjustActiveParam(dir);
    } else {
      if (dsp.screen == SCR_GUITAR_FX && dsp.fxTab == FX_PRESET) {
        dsp.presetIdx = (dsp.presetIdx + dir + UltraState::TOTAL_PRESETS) % UltraState::TOTAL_PRESETS;
        dsp.presetPage = dsp.presetIdx / 25;
      } else if (dsp.screen == SCR_KTV && dsp.ktvTab == KTV_PRESET) {
        dsp.applyKtvPreset(dsp.ktvPresetIdx + dir);
      } else {
        int maxParams = (dsp.screen == SCR_KTV && dsp.ktvTab == KTV_TONE) ? 4 : 3;
        dsp.subParamIdx = (dsp.subParamIdx + dir + maxParams) % maxParams;
      }
    }
    dsp.dirtyUI = true;
  }
  lastClk = clk;

  // Encoder SW: Klik Singkat vs Tahan (>= 600ms)
  int swState = digitalRead(PIN_ENC_SW);
  if (swState == LOW) {
    if (swDownAt == 0) {
      swDownAt = now;
      swHandledLong = false;
    } else if (!swHandledLong && (now - swDownAt >= 600)) {
      swHandledLong = true;
      dsp.otaArmed = false;
      if (dsp.encEditMode) dsp.encEditMode = false;
      else dsp.screen = SCR_HOME;
      dsp.dirtyUI = true;
    }
  } else if (swDownAt != 0) {
    if (!swHandledLong && (now - swDownAt >= 35)) {
      if (dsp.screen == SCR_HOME) {
        dsp.screen = (ScreenId)(SCR_GUITAR_FX + dsp.homeCursor);
        dsp.encEditMode = false;
        dsp.subParamIdx = 0;
        dsp.otaArmed = false;
      } else if (dsp.screen == SCR_SETTING) {
        if (dsp.settingCursor == 0) {
          dsp.simMode = (SimAnimMode)((dsp.simMode + 1) % 3);
        } else if (dsp.settingCursor == 1) {
          snprintf(dsp.statusMsg, sizeof(dsp.statusMsg), "%s", dsp.savePresets() ? "SAVED SD" : "NO SD");
        } else if (dsp.settingCursor == 2) {
          drawBootSplash();
        } else {
          if (!dsp.otaArmed) {
            dsp.otaArmed = true;
            snprintf(dsp.statusMsg, sizeof(dsp.statusMsg), "OTA ARM");
          } else {
            dsp.otaArmed = false;
            snprintf(dsp.statusMsg, sizeof(dsp.statusMsg), "OTA RUN");
            drawUI();
            triggerOtaFromScreen();
          }
        }
      } else {
        dsp.encEditMode = !dsp.encEditMode;
      }
      dsp.dirtyUI = true;
    }
    swDownAt = 0;
  }

  // Tombol fisik PREV / BYPASS / NEXT
  if (now - lastDeb > 180) {
    if (digitalRead(PIN_BTN_PREV) == LOW) {
      lastDeb = now;
      dsp.otaArmed = false;
      if (dsp.screen == SCR_GUITAR_FX) {
        dsp.fxTab = (FxSubTab)((dsp.fxTab + 4) % 5);
        dsp.encEditMode = false;
        dsp.subParamIdx = 0;
      } else if (dsp.screen == SCR_DLMS) {
        dsp.dlmsTab = (DlmsSubTab)((dsp.dlmsTab + 5) % 6);
        dsp.encEditMode = false;
        dsp.subParamIdx = 0;
      } else if (dsp.screen == SCR_KTV) {
        dsp.ktvTab = (KtvSubTab)((dsp.ktvTab + 2) % 3);
        dsp.encEditMode = false;
        dsp.subParamIdx = 0;
      } else {
        dsp.homeCursor = (dsp.homeCursor + UltraState::HOME_ITEMS - 1) % UltraState::HOME_ITEMS;
      }
      dsp.dirtyUI = true;
    } else if (digitalRead(PIN_BTN_NEXT) == LOW) {
      lastDeb = now;
      dsp.otaArmed = false;
      if (dsp.screen == SCR_GUITAR_FX) {
        dsp.fxTab = (FxSubTab)((dsp.fxTab + 1) % 5);
        dsp.encEditMode = false;
        dsp.subParamIdx = 0;
      } else if (dsp.screen == SCR_DLMS) {
        dsp.dlmsTab = (DlmsSubTab)((dsp.dlmsTab + 1) % 6);
        dsp.encEditMode = false;
        dsp.subParamIdx = 0;
      } else if (dsp.screen == SCR_KTV) {
        dsp.ktvTab = (KtvSubTab)((dsp.ktvTab + 1) % 3);
        dsp.encEditMode = false;
        dsp.subParamIdx = 0;
      } else {
        dsp.homeCursor = (dsp.homeCursor + 1) % UltraState::HOME_ITEMS;
      }
      dsp.dirtyUI = true;
    } else if (digitalRead(PIN_BTN_BYPASS) == LOW) {
      lastDeb = now;
      if (dsp.otaArmed) {
        dsp.otaArmed = false;
        snprintf(dsp.statusMsg, sizeof(dsp.statusMsg), "OTA CANCEL");
      } else {
        dsp.bypass = !dsp.bypass;
      }
      dsp.dirtyUI = true;
    }
  }

  // Simulasi animasi live di layar ST7789
  if (dsp.simMode != SIM_OFF && now - dsp.lastSimTick >= 65) {
    dsp.lastSimTick = now;
    dsp.animPhase++;
    drawSimWaveBar(dsp.animPhase);
  }
  if (dsp.simMode == SIM_AUTO_SCAN && now - dsp.lastScanTick >= 1400) {
    dsp.lastScanTick = now;
    if (dsp.screen == SCR_HOME) {
      dsp.homeCursor = (dsp.homeCursor + 1) % UltraState::HOME_ITEMS;
    } else if (dsp.screen == SCR_GUITAR_FX) {
      dsp.presetIdx = (dsp.presetIdx + 1) % UltraState::TOTAL_PRESETS;
      dsp.presetPage = dsp.presetIdx / 25;
    } else if (dsp.screen == SCR_KTV) {
      dsp.applyKtvPreset(dsp.ktvPresetIdx + 1);
    }
    dsp.dirtyUI = true;
  }

  if (dsp.dirtyUI) drawUI();
  delay(10);
}

#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <driver/i2s.h>
#include <SD.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <HTTPUpdate.h>
#include <math.h>

// Pin I2S & Hardware (sesuai build #7)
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
  SCR_SETTING,
  SCR_FILES,
  SCR_GALERI,
  SCR_VIDEO
};

enum FxSubTab { FX_PRESET = 0, FX_COMP, FX_GATE, FX_TONE, FX_EQ };
enum DlmsSubTab { DLMS_HT = 0, DLMS_EQ, DLMS_XO, DLMS_SUB, DLMS_TONE, DLMS_ATMOS };
enum AtmosMode { ATMOS_MOVIE = 0, ATMOS_MUSIC, ATMOS_GAME, ATMOS_LIVE };

struct GuitarPreset {
  char name[20];
  float drive;
  float tone;
  float comp;
  float gateThresh;
  float delayMix;
  float eqLow, eqMid, eqHigh;
};

struct UltraState {
  static constexpr int TOTAL_PRESETS = 50;
  static constexpr int SAMPLE_RATE   = 48000;
  static constexpr int DMA_FRAMES    = 256;

  ScreenId screen = SCR_HOME;
  int homeCursor = 0; // 0..5

  FxSubTab fxTab = FX_PRESET;
  int presetIdx = 0;     // 0..49
  int presetPage = 0;    // 0: 01-25, 1: 26-50

  DlmsSubTab dlmsTab = DLMS_ATMOS;
  AtmosMode atmosMode = ATMOS_MOVIE;
  int xoFreq = 110, xoSlope = 60, xoLpf = 55, xoHpf = 68;
  int subCutoff = 72, subGain = 68, subPhase = 60;
  int atmosSurr = 65, atmosHeight = 60, atmosLevel = 70;

  int levelPct = 66;     // 0..100
  bool bypass = false;
  bool sdReady = false;
  bool dirtyUI = true;

  GuitarPreset presets[TOTAL_PRESETS];
  float lpL = 0.0f, lpR = 0.0f;
  float gateEnv = 0.0f;
  int16_t dlyL[24000] = {0};
  int16_t dlyR[24000] = {0};
  int dlyIdx = 0;
  int dlyLen = 14400;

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
    const GuitarPreset &p = presets[presetIdx];
    const float vol = levelPct / 100.0f;
    const float alpha = 0.08f + p.tone * 0.72f;
    const float atmosScale = (atmosMode == ATMOS_MOVIE) ? 1.08f :
                             (atmosMode == ATMOS_LIVE)  ? 1.04f : 1.00f;

    for (size_t i = 0; i < frames; i++) {
      float inL = (rx[i * 2]     >> 8) / 8388608.0f;
      float inR = (rx[i * 2 + 1] >> 8) / 8388608.0f;

      if (bypass) {
        tx[i * 2]     = (int32_t)(inL * vol * 8388607.0f) << 8;
        tx[i * 2 + 1] = (int32_t)(inR * vol * 8388607.0f) << 8;
        continue;
      }

      float peak = fmaxf(fabsf(inL), fabsf(inR));
      gateEnv = (peak > p.gateThresh) ? (gateEnv * 0.85f + peak * 0.15f) : (gateEnv * 0.995f);
      float gateGain = (gateEnv < p.gateThresh) ? 0.0f : 1.0f;

      float dL = tanhf(inL * gateGain * p.drive);
      float dR = tanhf(inR * gateGain * p.drive);

      lpL += alpha * (dL - lpL);
      lpR += alpha * (dR - lpR);

      float echoL = dlyL[dlyIdx] / 32768.0f;
      float echoR = dlyR[dlyIdx] / 32768.0f;

      dlyL[dlyIdx] = (int16_t)(fmaxf(-1.0f, fminf(1.0f, lpL + echoL * 0.35f)) * 32767.0f);
      dlyR[dlyIdx] = (int16_t)(fmaxf(-1.0f, fminf(1.0f, lpR + echoR * 0.35f)) * 32767.0f);
      if (++dlyIdx >= dlyLen) dlyIdx = 0;

      float outL = (lpL + echoL * p.delayMix) * vol * atmosScale;
      float outR = (lpR + echoR * p.delayMix) * vol * atmosScale;

      tx[i * 2]     = (int32_t)(fmaxf(-1.0f, fminf(1.0f, outL)) * 8388607.0f) << 8;
      tx[i * 2 + 1] = (int32_t)(fmaxf(-1.0f, fminf(1.0f, outR)) * 8388607.0f) << 8;
    }
  }

  bool runHttpOta(const char *ssid, const char *pass, const char *binUrl) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, pass);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(250);
    if (WiFi.status() != WL_CONNECTED) return false;
    WiFiClient client;
    httpUpdate.rebootOnUpdate(true);
    return httpUpdate.update(client, binUrl) == HTTP_UPDATE_OK;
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

void drawHeader(const char *subTitle, const char *rightTag) {
  tft.fillScreen(TFT_BLACK);
  tft.drawRect(8, 8, 18, 12, TFT_WHITE);
  tft.drawRect(34, 8, 22, 12, TFT_WHITE);
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(11, 11); tft.print("BK");
  tft.setCursor(37, 11); tft.print("HM");

  tft.setCursor(190, 11);
  tft.printf("%s VOL %d%%", dsp.bypass ? "BYPASS" : "DSP ON", dsp.levelPct);

  tft.setTextColor(TFT_ORANGE, TFT_BLACK);
  tft.setCursor(10, 28);
  tft.print(subTitle);
  tft.setCursor(210, 28);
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

void drawUI() {
  if (dsp.screen == SCR_HOME) {
    drawHeader("DESKTOP • P19", dsp.sdReady ? "SD OK" : "NO SD");
    static const char *tiles[6] = {
      "Guitar FX", "DLMS", "Setting", "Files", "Galeri", "Video"
    };
    for (int i = 0; i < 6; i++) {
      int col = i % 3;
      int row = i / 3;
      int x = 10 + col * 104;
      int y = 46 + row * 78;
      uint16_t border = (dsp.homeCursor == i) ? TFT_CYAN : TFT_DARKGREY;
      tft.fillRoundRect(x, y, 96, 70, 6, 0x1082);
      tft.drawRoundRect(x, y, 96, 70, 6, border);
      tft.setTextColor(TFT_WHITE, 0x1082);
      tft.setTextSize(1);
      tft.setCursor(x + 14, y + 32);
      tft.print(tiles[i]);
    }
  } else if (dsp.screen == SCR_GUITAR_FX) {
    char sub[32];
    snprintf(sub, sizeof(sub), "FX • P%02d", dsp.presetIdx + 1);
    drawHeader(sub, dsp.presets[dsp.presetIdx].name);

    static const char *tabs[5] = {"50 Preset", "Comp", "Gate", "Tone", "EQ"};
    for (int t = 0; t < 5; t++) {
      int x = 10 + t * 61;
      uint16_t bg = (dsp.fxTab == t) ? TFT_ORANGE : 0x18E3;
      tft.fillRoundRect(x, 42, 57, 16, 3, bg);
      tft.setTextColor(TFT_WHITE, bg);
      tft.setCursor(x + 6, 46);
      tft.print(tabs[t]);
    }

    int start = dsp.presetPage * 25;
    for (int r = 0; r < 5; r++) {
      int idx = start + r;
      if (idx >= UltraState::TOTAL_PRESETS) break;
      int y = 66 + r * 26;
      uint16_t col = (idx == dsp.presetIdx) ? TFT_ORANGE : TFT_DARKGREY;
      tft.drawRoundRect(10, y, 300, 22, 4, col);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
      tft.setCursor(18, y + 7);
      tft.printf("%02d. %s", idx + 1, dsp.presets[idx].name);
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
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setCursor(14, 76);
    tft.printf("XO:%dHz Slope:%d LPF:%d HPF:%d", dsp.xoFreq, dsp.xoSlope, dsp.xoLpf, dsp.xoHpf);
    tft.setCursor(14, 104);
    tft.printf("SUB:%dHz Gain:%d Ph:%d", dsp.subCutoff, dsp.subGain, dsp.subPhase);
    tft.setCursor(14, 132);
    tft.printf("ATMOS Surr:%d H:%d L:%d", dsp.atmosSurr, dsp.atmosHeight, dsp.atmosLevel);
  } else {
    const char *label = (dsp.screen == SCR_SETTING) ? "SETTING / OTA" :
                        (dsp.screen == SCR_FILES)   ? "SD FILES" :
                        (dsp.screen == SCR_GALERI)  ? "GALERI" : "VIDEO";
    drawHeader(label, dsp.sdReady ? "READY" : "NO CARD");
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setCursor(16, 90);
    tft.printf("Module %s active.", label);
  }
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
  initI2S();
  drawUI();

  xTaskCreatePinnedToCore(audioTask, "AudioTask", 8192, nullptr, 3, nullptr, 1);
}

void loop() {
  static uint32_t lastDeb = 0;
  static int lastClk = HIGH;

  // Pot LEVEL (ADC)
  int rawPot = analogRead(PIN_POT_LEVEL);
  int newLvl = map(constrain(rawPot, 0, 4095), 0, 4095, 0, 100);
  if (abs(newLvl - dsp.levelPct) >= 2) {
    dsp.levelPct = newLvl;
    dsp.dirtyUI = true;
  }

  // Rotary Encoder
  int clk = digitalRead(PIN_ENC_CLK);
  if (clk != lastClk && clk == LOW) {
    int dir = (digitalRead(PIN_ENC_DT) != clk) ? 1 : -1;
    if (dsp.screen == SCR_HOME) {
      dsp.homeCursor = (dsp.homeCursor + dir + 6) % 6;
    } else if (dsp.screen == SCR_GUITAR_FX) {
      dsp.presetIdx = (dsp.presetIdx + dir + UltraState::TOTAL_PRESETS) % UltraState::TOTAL_PRESETS;
      dsp.presetPage = dsp.presetIdx / 25;
    } else if (dsp.screen == SCR_DLMS) {
      dsp.xoFreq = constrain(dsp.xoFreq + dir * 5, 40, 500);
    }
    dsp.dirtyUI = true;
  }
  lastClk = clk;

  if (millis() - lastDeb > 180) {
    if (digitalRead(PIN_ENC_SW) == LOW) {
      lastDeb = millis();
      if (dsp.screen == SCR_HOME) {
        dsp.screen = (ScreenId)(SCR_GUITAR_FX + dsp.homeCursor);
      } else {
        dsp.screen = SCR_HOME;
      }
      dsp.dirtyUI = true;
    } else if (digitalRead(PIN_BTN_PREV) == LOW) {
      lastDeb = millis();
      if (dsp.screen == SCR_GUITAR_FX) {
        dsp.presetIdx = (dsp.presetIdx + UltraState::TOTAL_PRESETS - 1) % UltraState::TOTAL_PRESETS;
        dsp.presetPage = dsp.presetIdx / 25;
      } else {
        dsp.homeCursor = (dsp.homeCursor + 5) % 6;
      }
      dsp.dirtyUI = true;
    } else if (digitalRead(PIN_BTN_NEXT) == LOW) {
      lastDeb = millis();
      if (dsp.screen == SCR_GUITAR_FX) {
        dsp.presetIdx = (dsp.presetIdx + 1) % UltraState::TOTAL_PRESETS;
        dsp.presetPage = dsp.presetIdx / 25;
      } else {
        dsp.homeCursor = (dsp.homeCursor + 1) % 6;
      }
      dsp.dirtyUI = true;
    } else if (digitalRead(PIN_BTN_BYPASS) == LOW) {
      lastDeb = millis();
      dsp.bypass = !dsp.bypass;
      dsp.dirtyUI = true;
    }
  }

  if (dsp.dirtyUI) drawUI();
  delay(10);
}

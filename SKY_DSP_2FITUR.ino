#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <driver/i2s.h>
#include <SD.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <HTTPUpdate.h>
#include <math.h>

static constexpr i2s_port_t I2S_PORT = I2S_NUM_0;
static constexpr int PIN_I2S_BCLK    = 4;
static constexpr int PIN_I2S_LRCK    = 5;
static constexpr int PIN_I2S_DOUT    = 6;
static constexpr int PIN_I2S_DIN     = 7;

static constexpr int PIN_SD_CS       = 15;
static constexpr int PIN_BTN_PREV    = 12;
static constexpr int PIN_BTN_BYPASS  = 13;
static constexpr int PIN_BTN_NEXT    = 14;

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

struct DspPreset {
  char name[20];
  float drive;
  float tone;
  float level;
  float gateThresh;
  float mixDelay;
};

class SkyDspEngine {
public:
  static constexpr int TOTAL_PRESETS = 50;
  static constexpr int SAMPLE_RATE   = 48000;
  static constexpr int DMA_FRAMES    = 256;

  DspPreset presets[TOTAL_PRESETS];
  int activePreset = 0;
  bool bypass = false;
  bool sdReady = false;

  float lpStateL = 0.0f, lpStateR = 0.0f;
  float gateEnv = 0.0f;
  int16_t delayBufL[24000] = {0};
  int16_t delayBufR[24000] = {0};
  int delayIdx = 0;
  int delaySamples = 14400;

  void initDefaults() {
    for (int i = 0; i < TOTAL_PRESETS; i++) {
      snprintf(presets[i].name, sizeof(presets[i].name), "SKY-%02d", i + 1);
      presets[i].drive      = 1.2f + (i % 10) * 0.85f;
      presets[i].tone       = 0.55f;
      presets[i].level      = 1.0f;
      presets[i].gateThresh = 0.008f;
      presets[i].mixDelay   = (i % 5 == 0) ? 0.25f : 0.12f;
    }
  }

  bool initSD(int csPin) {
    sdReady = SD.begin(csPin);
    if (!sdReady) return false;
    if (!SD.exists("/skydsp")) SD.mkdir("/skydsp");
    loadAllPresets();
    return true;
  }

  void loadAllPresets() {
    if (!sdReady) return;
    File f = SD.open("/skydsp/presets.bin", FILE_READ);
    if (!f) return;
    if (f.size() == sizeof(presets)) {
      f.read(reinterpret_cast<uint8_t*>(presets), sizeof(presets));
    }
    f.close();
  }

  bool saveAllPresets() {
    if (!sdReady) return false;
    File f = SD.open("/skydsp/presets.bin", FILE_WRITE);
    if (!f) return false;
    size_t written = f.write(reinterpret_cast<uint8_t*>(presets), sizeof(presets));
    f.close();
    return written == sizeof(presets);
  }

  void processBlock(int32_t *rxBuf, int32_t *txBuf, size_t frames) {
    const DspPreset &p = presets[activePreset];
    const float alpha = 0.08f + p.tone * 0.72f;

    for (size_t i = 0; i < frames; i++) {
      float inL = (rxBuf[i * 2]     >> 8) / 8388608.0f;
      float inR = (rxBuf[i * 2 + 1] >> 8) / 8388608.0f;

      if (bypass) {
        txBuf[i * 2]     = (int32_t)(inL * 8388607.0f) << 8;
        txBuf[i * 2 + 1] = (int32_t)(inR * 8388607.0f) << 8;
        continue;
      }

      float peak = fmaxf(fabsf(inL), fabsf(inR));
      gateEnv = (peak > p.gateThresh) ? (gateEnv * 0.85f + peak * 0.15f)
                                      : (gateEnv * 0.995f);
      float gateGain = (gateEnv < p.gateThresh) ? 0.0f : 1.0f;

      float drvL = tanhf(inL * gateGain * p.drive);
      float drvR = tanhf(inR * gateGain * p.drive);

      lpStateL += alpha * (drvL - lpStateL);
      lpStateR += alpha * (drvR - lpStateR);

      float dL = delayBufL[delayIdx] / 32768.0f;
      float dR = delayBufR[delayIdx] / 32768.0f;

      float fbL = lpStateL + dL * 0.35f;
      float fbR = lpStateR + dR * 0.35f;
      delayBufL[delayIdx] = (int16_t)(fmaxf(-1.0f, fminf(1.0f, fbL)) * 32767.0f);
      delayBufR[delayIdx] = (int16_t)(fmaxf(-1.0f, fminf(1.0f, fbR)) * 32767.0f);

      delayIdx++;
      if (delayIdx >= delaySamples) delayIdx = 0;

      float outL = (lpStateL + dL * p.mixDelay) * p.level;
      float outR = (lpStateR + dR * p.mixDelay) * p.level;

      outL = fmaxf(-1.0f, fminf(1.0f, outL));
      outR = fmaxf(-1.0f, fminf(1.0f, outR));

      txBuf[i * 2]     = (int32_t)(outL * 8388607.0f) << 8;
      txBuf[i * 2 + 1] = (int32_t)(outR * 8388607.0f) << 8;
    }
  }

  bool runHttpOta(const char *ssid, const char *pass, const char *binUrl) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, pass);
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
      delay(250);
    }
    if (WiFi.status() != WL_CONNECTED) return false;

    WiFiClient client;
    httpUpdate.rebootOnUpdate(true);
    t_httpUpdate_return ret = httpUpdate.update(client, binUrl);
    return ret == HTTP_UPDATE_OK;
  }
};

SkyDspEngine dsp;

int32_t rxBuf[SkyDspEngine::DMA_FRAMES * 2];
int32_t txBuf[SkyDspEngine::DMA_FRAMES * 2];

void initI2S() {
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX),
    .sample_rate = SkyDspEngine::SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 4,
    .dma_buf_len = SkyDspEngine::DMA_FRAMES,
    .use_apll = false,
    .tx_desc_auto_clear = true,
    .fixed_mclk = 0
  };

  i2s_pin_config_t pin_config = {
    .bck_io_num = PIN_I2S_BCLK,
    .ws_io_num = PIN_I2S_LRCK,
    .data_out_num = PIN_I2S_DOUT,
    .data_in_num = PIN_I2S_DIN
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, nullptr);
  i2s_set_pin(I2S_PORT, &pin_config);
}

void drawUI() {
  const DspPreset &p = dsp.presets[dsp.activePreset];
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(16, 16);
  tft.print("SKY DSP ESP32-S3");

  tft.setCursor(16, 64);
  tft.printf("Preset: %02d/%02d %s", dsp.activePreset + 1, SkyDspEngine::TOTAL_PRESETS, p.name);

  tft.setCursor(16, 104);
  tft.printf("Mode: %s", dsp.bypass ? "BYPASS" : "DSP ACTIVE");

  tft.setCursor(16, 144);
  tft.printf("SD: %s", dsp.sdReady ? "OK" : "NO CARD");
}

void audioTask(void *pvParameters) {
  (void)pvParameters;
  size_t bytesRead = 0;
  size_t bytesWritten = 0;

  while (true) {
    esp_err_t err = i2s_read(I2S_PORT, rxBuf, sizeof(rxBuf), &bytesRead, portMAX_DELAY);
    if (err == ESP_OK && bytesRead > 0) {
      size_t frames = bytesRead / (sizeof(int32_t) * 2);
      dsp.processBlock(rxBuf, txBuf, frames);
      i2s_write(I2S_PORT, txBuf, frames * sizeof(int32_t) * 2, &bytesWritten, portMAX_DELAY);
    }
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_BTN_PREV, INPUT_PULLUP);
  pinMode(PIN_BTN_BYPASS, INPUT_PULLUP);
  pinMode(PIN_BTN_NEXT, INPUT_PULLUP);

  dsp.initDefaults();
  dsp.initSD(PIN_SD_CS);

  tft.init();
  tft.setRotation(1);
  initI2S();
  drawUI();

  xTaskCreatePinnedToCore(audioTask, "AudioTask", 8192, nullptr, 3, nullptr, 1);
}

void loop() {
  static uint32_t lastDeb = 0;
  if (millis() - lastDeb > 180) {
    bool changed = false;
    if (digitalRead(PIN_BTN_PREV) == LOW) {
      dsp.activePreset = (dsp.activePreset <= 0) ? (SkyDspEngine::TOTAL_PRESETS - 1) : (dsp.activePreset - 1);
      changed = true;
    } else if (digitalRead(PIN_BTN_NEXT) == LOW) {
      dsp.activePreset = (dsp.activePreset + 1) % SkyDspEngine::TOTAL_PRESETS;
      changed = true;
    } else if (digitalRead(PIN_BTN_BYPASS) == LOW) {
      dsp.bypass = !dsp.bypass;
      changed = true;
    }
    if (changed) {
      lastDeb = millis();
      drawUI();
    }
  }
  delay(10);
}

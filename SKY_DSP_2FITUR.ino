#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <driver/i2s.h>

// Konfigurasi pin dasar ESP32-S3 (sesuaikan dengan wiring SKY DSP kamu)
static constexpr i2s_port_t I2S_PORT = I2S_NUM_0;
static constexpr int PIN_I2S_BCLK    = 4;
static constexpr int PIN_I2S_LRCK    = 5;
static constexpr int PIN_I2S_DOUT    = 6;
static constexpr int PIN_I2S_DIN     = 7;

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
      cfg.spi_host   = SPI2_HOST;
      cfg.spi_mode   = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read  = 16000000;
      cfg.spi_3wire  = true;
      cfg.use_lock   = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.mosi_io_num = 11;
      cfg.miso_io_num = -1;
      cfg.sclk_io_num = 10;
      cfg.quadwp_io_num = -1;
      cfg.quadhd_io_num = -1;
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

int currentPreset = 1;
bool bypassEnabled = false;

void initI2S() {
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX),
    .sample_rate = 48000,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 4,
    .dma_buf_len = 256,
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
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(16, 16);
  tft.print("SKY DSP ESP32-S3");

  tft.setCursor(16, 64);
  tft.printf("Preset: %02d / 50", currentPreset);

  tft.setCursor(16, 104);
  tft.printf("Mode: %s", bypassEnabled ? "BYPASS" : "DSP ACTIVE");
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_BTN_PREV, INPUT_PULLUP);
  pinMode(PIN_BTN_BYPASS, INPUT_PULLUP);
  pinMode(PIN_BTN_NEXT, INPUT_PULLUP);

  tft.init();
  tft.setRotation(1);
  initI2S();
  drawUI();
}

void loop() {
  static uint32_t lastDeb = 0;
  if (millis() - lastDeb > 180) {
    bool changed = false;
    if (digitalRead(PIN_BTN_PREV) == LOW) {
      currentPreset = (currentPreset <= 1) ? 50 : currentPreset - 1;
      changed = true;
    } else if (digitalRead(PIN_BTN_NEXT) == LOW) {
      currentPreset = (currentPreset >= 50) ? 1 : currentPreset + 1;
      changed = true;
    } else if (digitalRead(PIN_BTN_BYPASS) == LOW) {
      bypassEnabled = !bypassEnabled;
      changed = true;
    }
    if (changed) {
      lastDeb = millis();
      drawUI();
    }
  }
}

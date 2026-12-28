name: Build SKY DSP ESP32-S3

on:
  push:
    branches: [ main, master, utama ]
  workflow_dispatch:

jobs:
  build:
    runs-on: ubuntu-latest
    steps:
      - name: Checkout repo
        uses: actions/checkout@v4

      - name: Setup Python & PlatformIO
        uses: actions/setup-python@v5
        with:
          python-version: '3.11'

      - name: Install PlatformIO
        run: pip install --upgrade platformio

      - name: Prepare src main.ino
        run: |
          rm -rf src
          mkdir -p src
          if [ -f SKY_DSP_2FITUR.ino ]; then
            cp SKY_DSP_2FITUR.ino src/main.ino
          elif [ -f SKY_DSP_2FITUR.ino.txt ]; then
            cp SKY_DSP_2FITUR.ino.txt src/main.ino
          else
            echo "SKY_DSP_2FITUR.ino tidak ditemukan"
            exit 1
          fi

      - name: Build ESP32-S3 firmware
        run: pio run -e sky_dsp_s3

      - name: Upload firmware.bin artifact
        uses: actions/upload-artifact@v4
        with:
          name: sky-dsp-esp32s3-bin
          path: .pio/build/sky_dsp_s3/firmware.bin

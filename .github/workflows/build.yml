name: Build ESP32 Firmware (.bin)

on:
  workflow_dispatch:
  push:
    branches: [ "main" ]

jobs:
  build:
    runs-on: ubuntu-latest
    steps:
      - name: Checkout code
        uses: actions/checkout@v4

      - name: Install arduino-cli
        run: |
          curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=/usr/local/bin sh
          arduino-cli version

      - name: Configure ESP32 core and Blynk library
        run: |
          arduino-cli config init
          arduino-cli config add board_manager.additional_urls https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
          arduino-cli core update-index
          arduino-cli core install esp32:esp32
          arduino-cli lib install Blynk

      - name: Compile sketch to .bin
        run: |
          mkdir -p build_out
          INO_FILE=$(find . -maxdepth 4 -name "*.ino" | head -n 1)
          echo "Found sketch: $INO_FILE"
          test -n "$INO_FILE"
          BASE_NAME=$(basename "$INO_FILE" .ino)
          mkdir -p "/tmp/$BASE_NAME"
          cp "$INO_FILE" "/tmp/$BASE_NAME/$BASE_NAME.ino"
          arduino-cli compile --fqbn esp32:esp32:esp32 --output-dir ./build_out "/tmp/$BASE_NAME/$BASE_NAME.ino"

      - name: Upload .bin artifact
        uses: actions/upload-artifact@v4
        with:
          name: esp32-firmware-bin
          path: ./build_out/*.bin

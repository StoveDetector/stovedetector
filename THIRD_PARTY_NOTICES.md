# Third-Party Notices

StoveDetector source code and hardware design files are licensed under the **MIT License** (see [LICENSE](LICENSE)).

Pre-built firmware release binaries (`stovedetector-r5-*.bin`, `stovedetector-devkitc-*.bin`) link the following third-party open-source components:

| Component | License | Source |
|---|---|---|
| **Arduino-ESP32** | LGPL-2.1 | https://github.com/espressif/arduino-esp32 |
| **ESP-IDF** (Espressif IoT Development Framework) | Apache-2.0 | https://github.com/espressif/esp-idf |
| **Adafruit MLX90640 Library** (incl. Melexis API) | BSD-3-Clause / Apache-2.0 | https://github.com/adafruit/Adafruit_MLX90640 |
| **Adafruit BusIO** | MIT | https://github.com/adafruit/Adafruit_BusIO |
| **ArduinoJson** | MIT | https://github.com/bblanchon/ArduinoJson |
| **WiFiManager** (tzapu) | MIT | https://github.com/tzapu/WiFiManager |

You can rebuild the firmware from source against your own version of these libraries using PlatformIO (`cd firmware && pio run -e esp32s3`).

// StoveDetector Open-Source ESP32-S3 Firmware
//
// Core 1: 4 Hz thermal safety task (MLX90640 -> ThermalObserver -> piezo alarm)
// Core 0: Optional WiFi setup portal, local thermal web UI, and HTTP webhooks
//
// Safety detection and local alarming work 100% offline even without WiFi.
#include <Arduino.h>

#include "config.h"
#include "hardware.h"
#include "safety.h"
#include "settings.h"
#include "web.h"

void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.printf("\n[boot] StoveDetector %s\n", SD_FW_VERSION);

    settings::begin();
    hw::buzzerBegin();

    // Start safety watching first on Core 1 so WiFi never delays protection.
    safety::start();

    // Start non-blocking WiFi portal + local web dashboard on Core 0.
    web::begin();
}

void loop() {
    web::loop();
    delay(10);
}

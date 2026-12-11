// StoveDetector — R5 hardware pinout and build-wide constants.
#pragma once

#define SD_FW_VERSION "1.0.0-oss"

// ---- Wiring -----------------------------------------------------------------
// Default target: Seeed XIAO ESP32-S3 (StoveDetector Carrier R5).
//   MLX90640  VIN -> 3V3   GND -> GND   SDA -> D4 (GPIO5)   SCL -> D5 (GPIO6)
//   Piezo     +   -> D10 (GPIO9)        -   -> D9 (GPIO8, held LOW as return)
// Legacy pre-R3b units wired the piezo to D3 (GPIO4); both pins share one LEDC
// channel so one firmware sounds on either wiring.
// Build with -DSD_BOARD_DEVKITC for ESP32-S3-DevKitC-1 (SDA=8, SCL=9, Buzzer=4).
#if defined(SD_BOARD_DEVKITC)
#define SD_PIN_SDA 8
#define SD_PIN_SCL 9
#define SD_PIN_BUZZER 4
#else
#define SD_PIN_SDA 5            // XIAO D4
#define SD_PIN_SCL 6            // XIAO D5
#define SD_PIN_BUZZER 9         // XIAO D10
#define SD_PIN_BUZZER_LEGACY 4  // XIAO D3 (legacy piezo wiring)
#define SD_PIN_BUZZER_RETURN 8  // XIAO D9 (held LOW as piezo return)
#endif

#define SD_PIN_BOOT_BUTTON 0    // Hold 5 s to reopen WiFi setup portal

// ---- Safety Loop ------------------------------------------------------------
#define SD_THERMAL_HZ 4
#define SD_WATCHDOG_S 10
#define SD_ALERT_INTERVAL_S 15
#define SD_FAULT_CHIRP_S 60

// ---- Defaults & Bounds ------------------------------------------------------
#define SD_HOT_MIN_C 29
#define SD_HOT_DEFAULT_C 65
#define SD_HOT_MAX_C 300

#define SD_TIMEOUT_MIN_S 30
#define SD_TIMEOUT_DEFAULT_S 300
#define SD_TIMEOUT_MAX_S 3600

#define SD_ROOM_MIN_C 10
#define SD_ROOM_DEFAULT_C 22
#define SD_ROOM_MAX_C 40

#define SD_MASK_MAX_COVERAGE_PCT 40

// ---- Hand-Over-Sensor Snooze ------------------------------------------------
#define SD_HAND_SNOOZE_STEP_S (15 * 60)
#define SD_HAND_SNOOZE_MAX_S (60 * 60)
#define SD_WEB_SNOOZE_MAX_MIN 180

// ---- Piezo Buzzer -----------------------------------------------------------
// 3000 Hz is the peak resonant frequency of the Murata PKLCS1212E4001-R1 in
// the closed R5 enclosure. Passive piezos are loudest at 50% PWM duty.
#define SD_BUZZER_HZ 3000
#define SD_BUZZER_VOL_DEFAULT 100
#define SD_BUZZER_BEEPS 3
#define SD_BUZZER_ON_MS 200
#define SD_BUZZER_OFF_MS 150

// ---- Network & Local Portal -------------------------------------------------
#define SD_AP_PREFIX "StoveDetector-"
#define SD_MDNS_HOST "stovedetector"
#define SD_PORTAL_TIMEOUT_S 180
#define SD_BOOT_HOLD_MS 5000
#define SD_WEBHOOK_URL_MAX 192

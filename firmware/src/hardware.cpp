#include "hardware.h"

#include <Adafruit_MLX90640.h>
#include <Wire.h>
#include <esp_task_wdt.h>
#include <math.h>

#include "config.h"
#include "flagged_pixels.h"
#include "frame.h"

namespace hw {

namespace {
Adafruit_MLX90640 mlx;
bool mlx_ok = false;
sd::FlaggedPixels flagged;
const int kBuzzerChannel = 0;
const int kBuzzerResolution = 10;
const int kFullOn = (1 << kBuzzerResolution) - 1;

// Map user volume 0..100% onto passive piezo duty 0..50% (50% square wave is
// loudest; active buzzers take full DC high).
int volToDuty(int vol_pct, bool active) {
    if (vol_pct <= 0) return 0;
    if (active) return kFullOn;
    const int duty_pct = (constrain(vol_pct, 0, 100) * 50) / 100;
    return (duty_pct * kFullOn) / 100;
}

void i2cRecover() {
    Wire.end();
    pinMode(SD_PIN_SDA, INPUT_PULLUP);
    pinMode(SD_PIN_SCL, OUTPUT);
    for (int i = 0; i < 18; ++i) {
        digitalWrite(SD_PIN_SCL, LOW);
        delayMicroseconds(5);
        digitalWrite(SD_PIN_SCL, HIGH);
        delayMicroseconds(5);
    }
    pinMode(SD_PIN_SDA, OUTPUT);
    digitalWrite(SD_PIN_SDA, LOW);
    delayMicroseconds(5);
    digitalWrite(SD_PIN_SCL, HIGH);
    delayMicroseconds(5);
    digitalWrite(SD_PIN_SDA, HIGH);
    delayMicroseconds(5);
    pinMode(SD_PIN_SDA, INPUT_PULLUP);
    pinMode(SD_PIN_SCL, INPUT_PULLUP);
    Wire.begin(SD_PIN_SDA, SD_PIN_SCL);
    Wire.setTimeOut(50);
    Wire.setClock(400000);
}

void readFlagged() {
    static uint16_t words[sd::kPixels];
    flagged = sd::FlaggedPixels();
    for (int at = 0; at < sd::kPixels; at += 32) {
        const uint16_t addr = 0x2440 + at;
        Wire.beginTransmission(MLX90640_I2CADDR_DEFAULT);
        Wire.write(addr >> 8);
        Wire.write(addr & 0xFF);
        if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MLX90640_I2CADDR_DEFAULT, 64) != 64) {
            Serial.println("[thermal] failed to read factory bad-pixel list");
            return;
        }
        for (int i = 0; i < 32; ++i) words[at + i] = (uint16_t)(Wire.read() << 8) | (uint16_t)Wire.read();
    }
    if (!sd::findFlagged(words, &flagged)) {
        Serial.println("[thermal] bad-pixel list out of range; ignoring");
        return;
    }
    Serial.printf("[thermal] %d factory bad pixel(s) interpolated\n", flagged.n);
}

bool dataReady(uint32_t timeout_ms) {
    const uint32_t start = millis();
    do {
        Wire.beginTransmission(MLX90640_I2CADDR_DEFAULT);
        Wire.write(0x80);
        Wire.write(0x00);
        if (Wire.endTransmission(false) == 0 && Wire.requestFrom((int)MLX90640_I2CADDR_DEFAULT, 2) == 2) {
            const uint16_t status = (uint16_t)(Wire.read() << 8) | (uint16_t)Wire.read();
            if (status & 0x0008) return true;
        }
        delay(5);
    } while (millis() - start < timeout_ms);
    return false;
}
}  // namespace

bool thermalPresent() {
    Wire.beginTransmission(MLX90640_I2CADDR_DEFAULT);
    return Wire.endTransmission() == 0;
}

String i2cDiagnose() {
    Wire.end();
    pinMode(SD_PIN_SDA, INPUT_PULLDOWN);
    pinMode(SD_PIN_SCL, INPUT_PULLDOWN);
    delay(20);
    const bool sda_up = digitalRead(SD_PIN_SDA) == HIGH;
    const bool scl_up = digitalRead(SD_PIN_SCL) == HIGH;

    Wire.begin(SD_PIN_SDA, SD_PIN_SCL);
    Wire.setTimeOut(50);
    Wire.setClock(100000);
    String found;
    int n = 0;
    for (uint8_t addr = 0x08; addr < 0x78; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            char hex[8];
            snprintf(hex, sizeof(hex), "\"0x%02x\"", addr);
            if (n++) found += ",";
            found += hex;
        }
    }
    Wire.setClock(400000);

    return "{\"sda_pin\":" + String(SD_PIN_SDA) + ",\"scl_pin\":" + String(SD_PIN_SCL) +
           ",\"sda_pulled_up\":" + (sda_up ? "true" : "false") +
           ",\"scl_pulled_up\":" + (scl_up ? "true" : "false") + ",\"addresses\":[" + found + "]}";
}

int flaggedPixels() { return flagged.n; }

float thermalDieTemp() {
    if (!mlx_ok) return NAN;
    const float ta = mlx.getTa(false);
    return (isfinite(ta) && ta > -100.0f && ta < 200.0f) ? ta : NAN;
}

bool thermalBegin() {
    Wire.begin(SD_PIN_SDA, SD_PIN_SCL);
    Wire.setTimeOut(50);
    Wire.setClock(400000);

    // Pre-probe before mlx.begin() so missing sensor retries never leak
    // Adafruit_I2CDevice allocations on heap.
    bool recovered = false;
    if (!thermalPresent()) {
        i2cRecover();
        if (!thermalPresent()) {
            Serial.println("[thermal] MLX90640 not found at 0x33");
            mlx_ok = false;
            return false;
        }
        recovered = true;
    }
    if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
        i2cRecover();
        if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
            Serial.println("[thermal] MLX90640 init failed");
            mlx_ok = false;
            return false;
        }
        recovered = true;
    }
    if (recovered) Serial.println("[thermal] recovered stuck I2C bus");

    readFlagged();
    mlx.setMode(MLX90640_CHESS);
    mlx.setResolution(MLX90640_ADC_18BIT);
    mlx.setRefreshRate(MLX90640_8_HZ);

    // Discard 3 warm-up frames after refresh rate setup.
    static float throwaway[sd::kPixels];
    for (int i = 0; i < 3; ++i) {
        esp_task_wdt_reset();
        if (!dataReady(1000)) {
            mlx_ok = false;
            return false;
        }
        mlx.getFrame(throwaway);
    }

    mlx_ok = true;
    Serial.println("[thermal] MLX90640 ready (8 Hz, 400 kHz I2C)");
    return true;
}

bool thermalRead(float* frame) {
    if (!mlx_ok) return false;
    static float raw[sd::kPixels];
    if (!dataReady(1000)) return false;
    if (mlx.getFrame(raw) != 0) return false;
    sd::correctFlagged(raw, flagged);
    for (int r = 0; r < sd::kRows; ++r) {
        const int src = (sd::kRows - 1 - r) * sd::kCols;
        for (int c = 0; c < sd::kCols; ++c) frame[r * sd::kCols + c] = raw[src + c];
    }
    return true;
}

void buzzerBegin() {
#ifdef SD_PIN_BUZZER_RETURN
    pinMode(SD_PIN_BUZZER_RETURN, OUTPUT);
    digitalWrite(SD_PIN_BUZZER_RETURN, LOW);
#endif
    ledcSetup(kBuzzerChannel, SD_BUZZER_HZ, kBuzzerResolution);
    ledcAttachPin(SD_PIN_BUZZER, kBuzzerChannel);
#ifdef SD_PIN_BUZZER_LEGACY
    ledcAttachPin(SD_PIN_BUZZER_LEGACY, kBuzzerChannel);
#endif
    ledcWrite(kBuzzerChannel, 0);
}

void buzz(int beeps, int vol_pct, int hz, bool active) {
    const int duty = volToDuty(vol_pct, active);
    if (duty == 0) return;
    if (!active) ledcChangeFrequency(kBuzzerChannel, constrain(hz, 500, 4000), kBuzzerResolution);
    for (int i = 0; i < beeps; ++i) {
        ledcWrite(kBuzzerChannel, duty);
        delay(SD_BUZZER_ON_MS);
        ledcWrite(kBuzzerChannel, 0);
        if (i < beeps - 1) delay(SD_BUZZER_OFF_MS);
    }
}

void faultChirp(int vol_pct, bool active) {
    const int duty = volToDuty(vol_pct, active);
    if (duty == 0) return;
    if (!active) ledcChangeFrequency(kBuzzerChannel, 3200, kBuzzerResolution);
    for (int i = 0; i < 2; ++i) {
        ledcWrite(kBuzzerChannel, duty);
        delay(40);
        ledcWrite(kBuzzerChannel, 0);
        delay(90);
    }
}

void ackBeeps(int n, bool maxed, int vol_pct, bool active) {
    const int duty = volToDuty(vol_pct, active);
    if (duty == 0) return;
    if (!active) ledcChangeFrequency(kBuzzerChannel, maxed ? 3500 : 2600, kBuzzerResolution);
    const int beeps = maxed ? 4 : constrain(n, 1, 4);
    const int on = maxed ? 60 : 110;
    const int off = maxed ? 60 : 160;
    for (int i = 0; i < beeps; ++i) {
        ledcWrite(kBuzzerChannel, duty);
        delay(on);
        ledcWrite(kBuzzerChannel, 0);
        if (i < beeps - 1) delay(off);
    }
}

void alarmOnChime(int vol_pct, bool active) {
    const int duty = volToDuty(vol_pct, active);
    if (duty == 0) return;
    const uint16_t hz[] = {3136, 2093}, ms[] = {140, 260};
    for (int i = 0; i < 2; ++i) {
        if (!active) ledcChangeFrequency(kBuzzerChannel, hz[i], kBuzzerResolution);
        ledcWrite(kBuzzerChannel, duty);
        delay(active ? (i ? 180 : 60) : ms[i]);
        ledcWrite(kBuzzerChannel, 0);
        if (!i) delay(60);
    }
}

void chime(Chime which, int vol_pct, bool active) {
    struct Note { uint16_t hz, ms; };
    static const Note kWatching[] = {{2093, 90}, {2637, 90}, {3136, 220}};
    static const Note kWiFi[] = {{2637, 80}, {3520, 160}};
    const Note* notes = which == Chime::Watching ? kWatching : kWiFi;
    const int n = which == Chime::Watching ? 3 : 2;
    if (vol_pct <= 0) return;
    if (active) {
        for (int i = 0; i < n; ++i) {
            ledcWrite(kBuzzerChannel, kFullOn);
            delay(50);
            ledcWrite(kBuzzerChannel, 0);
            if (i < n - 1) delay(60);
        }
        return;
    }
    const int duty_pct = (constrain(vol_pct, 0, 100) * 50) / 100;
    const float amp = 0.25f * sinf(PI * duty_pct / 100.0f);
    const int duty = (int)(asinf(amp) / PI * kFullOn);
    for (int i = 0; i < n; ++i) {
        ledcChangeFrequency(kBuzzerChannel, notes[i].hz, kBuzzerResolution);
        ledcWrite(kBuzzerChannel, duty);
        delay(notes[i].ms);
        ledcWrite(kBuzzerChannel, 0);
        if (i < n - 1) delay(30);
    }
}

}  // namespace hw

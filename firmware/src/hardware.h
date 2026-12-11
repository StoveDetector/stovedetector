#pragma once

#include <Arduino.h>

namespace hw {

bool thermalBegin();
bool thermalRead(float* frame);  // 24x32 row-major, vertically flipped
bool thermalPresent();           // cheap I2C probe of 0x33
int flaggedPixels();             // factory bad pixels corrected per frame
float thermalDieTemp();          // cached MLX90640 die temp (degC), or NAN
String i2cDiagnose();            // JSON pull-up & bus scan report

void buzzerBegin();
void buzz(int beeps, int vol_pct, int hz, bool active = false);

enum class Chime { Watching, WiFi };
void chime(Chime which, int vol_pct, bool active = false);
void faultChirp(int vol_pct, bool active = false);
void ackBeeps(int n, bool maxed, int vol_pct, bool active = false);
void alarmOnChime(int vol_pct, bool active = false);

}  // namespace hw

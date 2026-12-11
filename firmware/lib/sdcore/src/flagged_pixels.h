// StoveDetector ESP32 — the MLX90640's own list of bad pixels (datasheet §9,
// "False pixel correction", and the notes to §11.1).
//
// Each sensor may have up to 4 pixels, never adjacent, that the factory found
// broken (calibration word 0: no usable reading) or out of calibration spec
// (the word's lowest bit set: an "outlier", whose reading can be plausibly
// wrong). The list is in the sensor's EEPROM; Melexis recommends replacing
// those pixels with their neighbours. The Adafruit driver reads the list but
// never applies it, so the firmware does, before the frame reaches anything
// else. The replacement follows Melexis' MLX90640_BadPixelsCorrection for
// chess mode: the median of the four diagonal neighbours, which are read in
// the same sub-page as the pixel itself.
//
// Sensor order (row 0 = the sensor's first row, before the firmware's flip).
// No Python original: firmware-only, tested by esp32/test/flagged/run.py.
#pragma once

#include <cstdint>

#include "frame.h"

namespace sd {

constexpr int kMaxFlagged = 4;  // the datasheet's maximum; more means the EEPROM read went wrong

struct FlaggedPixels {
    uint16_t idx[kMaxFlagged] = {};
    int n = 0;
};

// From the 768 per-pixel calibration words (EEPROM 0x2440..0x273F). False
// when more pixels are flagged than any real sensor has: then nothing is
// flagged, rather than trusting a bad read.
bool findFlagged(const uint16_t* pixel_words, FlaggedPixels* out);

// Replace each flagged pixel in a sensor-order frame, in place.
void correctFlagged(float* frame, const FlaggedPixels& flagged);

}  // namespace sd

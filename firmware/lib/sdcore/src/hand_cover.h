// StoveDetector ESP32 — "hand over the sensor" gesture.
//
// Holding a hand over the thermal sensor silences the alarm for a while
// (safety.cpp decides how long). A false trigger silences the alarm, so the
// test is strict and anything doubtful is simply not a hand:
//   - nearly the whole view (the coolest 10 % included) is clearly warmer than
//     the scene usually is (its median, followed slowly while nothing covers
//     it), so a room that warms up slowly never counts;
//   - the view is no hotter than skin (a steam plume or a burner is), and
//   - it is even (a hand an inch from the lens is one blurred warm surface).
// Each `hold_s` of unbroken cover is one step; a dropped frame inside a hold
// is forgiven. Two short covers ("taps", each under tap_max_s) within
// tap_window_s are a double tap: clear the silence. A tap and a hold never
// mix: a cover that lasts longer than a tap is not one, and resets the count. No Python original: this is firmware-only, tested by
// esp32/test/hand/run.py. No heap, fixed-size state.
#pragma once

#include "frame.h"

namespace sd {

struct HandCoverConfig {
    float rise_c = 3.0f;         // the coolest 10 % must be this much above the scene's usual median
    float max_c = 40.0f;         // the warmest 10 % must be at most this (skin, not steam or a burner)
    float spread_c = 8.0f;       // warmest 10 % minus coolest 10 %: a covered lens sees one surface
    double hold_s = 3.0;         // unbroken cover per step
    double gap_s = 0.4;          // a gap this short does not break a cover (one dropped frame at 4 Hz)
    double tap_max_s = 1.25;     // a cover this short (or shorter) is a tap
    double tap_window_s = 3.0;   // two taps starting within this are a double tap
    double settle_s = 5.0;       // after a cover ends, the baseline waits this long before following again
    float baseline_alpha = 0.05f;  // per frame; about 5 s at 4 Hz
};

enum class HandEvent { None, Step, Clear };

class HandCover {
public:
    explicit HandCover(const HandCoverConfig& cfg = HandCoverConfig());

    // Step on the frame a hold completes one (every hold_s of cover); Clear
    // once a double tap has ended; otherwise None.
    HandEvent update(const float* frame, double now);

    bool covered() const { return cover_; }
    int holdSteps() const { return hold_steps_; }  // steps in the current hold; 0 between holds
    float baseline() const { return base_; }

    HandCoverConfig cfg;

private:
    bool has_base_ = false;
    float base_ = 0.0f;
    bool cover_ = false;
    double cover_start_ = -1.0, last_cover_ = -1e9, next_step_ = 0.0;
    double first_tap_ = -1e9;  // when the last lone tap started
    int hold_steps_ = 0;
    int hist_[128] = {};
    float percentile(float frac) const;
};

}  // namespace sd

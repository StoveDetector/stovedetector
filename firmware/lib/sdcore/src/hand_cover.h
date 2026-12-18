// StoveDetector ESP32 — "hand over the sensor" gesture.
//
// Holding a hand in front of the thermal sensor silences the stove alarm
// (safety.cpp grants 15 min + 1 beep after 2 s, 30 min + 2 beeps after 4 s,
// up to 60 min). Because the MLX90640 has an ultra-wide 110x75 deg field of
// view, a hand held naturally a couple of inches in front of the window covers
// the central aperture and most of the view while leaving peripheral corners
// (cold wall or a hot pot edge) uncovered:
//   - the central 14x20 optical aperture (rows 5..18, cols 6..25) must show one
//     smooth, skin-temperature surface clearly warmer than the room baseline;
//   - at least min_skin_frac (45 %) of the full 32x24 frame must also lie in
//     that skin band, so distant cookware or someone standing at the stove
//     never qualifies; and
//   - upward baseline drift tracks the cool background (p40) with a tight slew
//     cap (max_base_rate_c), so an approaching hand never poisons the baseline
//     while slow room warming still tracks smoothly.
// Each `hold_s` (2 s) of unbroken cover is one step; a single dropped frame
// inside a hold is forgiven. Two short covers ("taps", each <= tap_max_s)
// within tap_window_s are a double tap: clear the silence.
// Tested by esp32/test/hand/run.py and esp32/test/stovesim. No heap, no stack
// frame buffers.
#pragma once

#include <cstdint>

#include "frame.h"

namespace sd {

struct HandCoverConfig {
    float rise_c = 3.0f;               // central aperture cp20 must sit this much above scene baseline
    float max_c = 42.0f;               // central aperture cp85 ceiling (skin, not steam or a burner)
    float spread_c = 8.0f;             // central aperture cp85 - cp20: a close hand is one smooth surface
    float min_skin_frac = 0.45f;       // share of all 768 pixels in [base + rise_c, max_c]
    double hold_s = 2.0;               // unbroken cover per 15-min snooze step (2 s -> 15m, 4 s -> 30m)
    double gap_s = 0.4;                // a gap this short does not break a cover (one dropped frame at 4 Hz)
    double tap_max_s = 1.0;            // a cover this short (or shorter) is a tap
    double tap_window_s = 3.0;         // two taps starting within this are a double tap
    double settle_s = 3.0;             // after a cover ends, upward baseline drift waits this long
    float baseline_alpha = 0.05f;      // per frame (~5 s at 4 Hz)
    float baseline_down_alpha = 0.15f; // faster downward recovery if booted while covered
    float max_base_rate_c = 0.06f;     // degC/s cap on upward baseline drift (prevents hand-approach poisoning)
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
    double last_now_ = -1.0;
    double cover_start_ = -1.0, last_cover_ = -1e9, next_step_ = 0.0;
    double first_tap_ = -1e9;  // when the last lone tap started
    int hold_steps_ = 0;
    uint16_t hist_[128] = {};
    uint16_t center_hist_[128] = {};
    static float percentile(const uint16_t* hist, int total, float frac);
};

}  // namespace sd

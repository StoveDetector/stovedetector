// StoveDetector — human attendance motion detector (pure C++11, zero heap).
//
// Temporal bandpass on per-pixel |delta| plus a weighted-centroid path length,
// with pixels at cooktop heat (above hot_max in this frame or the last)
// excluded from the candidates. Tested by firmware/test/run.py.
#pragma once

#include "frame.h"

namespace sd {

struct MotionConfig {
    float body_min = 32.0f;
    float body_max = 40.0f;
    float transient_min = 2.8f;
    bool use_spatial_filter = false;
    int min_pixels = 2;
    double displacement_px = 2.0;
    int history = 5;
    float hot_max = 60.0f;  // a pixel above this (now or before) is never a candidate
    int max_pixels = 192;   // more changed pixels than this = a corrupted frame, not a person
    // Per-pixel high-frequency flutter gate: suppresses pixels with sustained
    // back-to-back sign-reversing thermal chatter (steam plumes, hood drafts,
    // appliance vents) while passing monotonic human body edges intact.
    // Set flutter_max <= 0 to disable.
    float flutter_alpha = 1.0f / 60.0f;  // EMA smoothing (~15 s tau at 4 Hz)
    float flutter_max = 0.12f;           // °C reversal EMA above which a pixel is excluded
};

class ThermalMotionDetector {
public:
    explicit ThermalMotionDetector(const MotionConfig& cfg = MotionConfig());

    bool update(const float* frame);

    // Diagnostics (same meaning as the Python last_* attributes).
    bool has_centroid = false;
    double centroid_row = 0.0, centroid_col = 0.0;
    double last_displacement = 0.0;
    float last_peak_dt = 0.0f;
    int last_pixel_count = 0;
    int last_excluded_count = 0;          // transient pixels dropped by the hot-pixel exclusion
    int last_flutter_excluded_count = 0;  // transient pixels dropped by the plume flutter gate
    bool last_garbage = false;            // the last frame changed more than max_pixels: ignored

private:
    MotionConfig cfg_;
    int seen_ = 0;
    float raw_prev_[kPixels];   // 2-tap Nyquist notch: sm[n] = 0.5 * (frame[n] + raw_prev_)
    float prev_[kPixels];       // sm[n-1]
    float prev2_[kPixels];      // sm[n-2] (4-tap Haar diff: sm[n] - sm[n-2] preserves 100% step gain)
    float prev_delta_[kPixels]; // previous 1-frame smoothed delta for sign-reversal flutter
    float flutter_[kPixels];    // EMA of back-to-back sign-reversal magnitude (°C)
    // Scratch buffers kept in the object (static BSS on ESP32) so update() puts
    // zero frame-sized arrays on the safety task's stack.
    float delta_buf_[kPixels];
    float d1_buf_[kPixels];
    bool body_buf_[kPixels];
    // Ring buffer of recent centroids (deque(maxlen=history)).
    double hist_r_[16], hist_c_[16];
    int hist_len_ = 0;
    int hist_head_ = 0;

    void pushHistory(double r, double c);
};

}  // namespace sd

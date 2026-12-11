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
    float transient_min = 2.5f;
    bool use_spatial_filter = false;
    int min_pixels = 2;
    double displacement_px = 2.0;
    int history = 5;
    float hot_max = 60.0f;  // a pixel above this (now or before) is never a candidate
    int max_pixels = 192;   // more changed pixels than this = a corrupted frame, not a person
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
    int last_excluded_count = 0;  // transient pixels dropped by the hot-pixel exclusion
    bool last_garbage = false;    // the last frame changed more than max_pixels: ignored

private:
    MotionConfig cfg_;
    int seen_ = 0;
    float raw_prev_[kPixels];  // 2-tap Nyquist notch: smooth[n] = 0.5 * (frame[n] + raw_prev_)
    float prev_[kPixels];
    // Ring buffer of recent centroids (deque(maxlen=history)).
    double hist_r_[16], hist_c_[16];
    int hist_len_ = 0;
    int hist_head_ = 0;

    void pushHistory(double r, double c);
};

}  // namespace sd

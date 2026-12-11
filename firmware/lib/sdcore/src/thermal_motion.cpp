#include "thermal_motion.h"

#include <algorithm>
#include <cmath>

namespace sd {

ThermalMotionDetector::ThermalMotionDetector(const MotionConfig& cfg) : cfg_(cfg) {
    if (cfg_.history > 16) cfg_.history = 16;
    if (cfg_.history < 1) cfg_.history = 1;
}

void ThermalMotionDetector::pushHistory(double r, double c) {
    // deque(maxlen=N).append: once full, the oldest entry falls off the front.
    const int idx = (hist_head_ + hist_len_) % cfg_.history;
    if (hist_len_ < cfg_.history) {
        hist_r_[idx] = r;
        hist_c_[idx] = c;
        ++hist_len_;
    } else {
        hist_r_[hist_head_] = r;
        hist_c_[hist_head_] = c;
        hist_head_ = (hist_head_ + 1) % cfg_.history;
    }
}

bool ThermalMotionDetector::update(const float* frame) {
    // 2-tap Nyquist notch [0.5, 0.5]: places an exact zero at fs/2 (cancelling
    // MLX90640 alternating chessboard sub-page flicker and cutting cold-pixel
    // delta noise by ~50%) while passing slow human motion (< 0.4 Hz) intact.
    if (seen_ == 0) {
        std::copy(frame, frame + kPixels, raw_prev_);
        seen_ = 1;
        return false;
    }
    float sm[kPixels];
    for (int i = 0; i < kPixels; ++i) sm[i] = 0.5f * (frame[i] + raw_prev_[i]);
    std::copy(frame, frame + kPixels, raw_prev_);
    if (seen_ == 1) {
        std::copy(sm, sm + kPixels, prev_);
        seen_ = 2;
        return false;
    }

    float delta[kPixels];
    bool body[kPixels];
    bool any_in_band = false;
    float peak_dt = 0.0f;
    int n = 0;
    int excluded = 0;
    int transients = 0;

    for (int i = 0; i < kPixels; ++i) {
        const float cur = sm[i];
        const float prev = prev_[i];
        const float d = cur - prev;  // float32 arithmetic, as numpy
        delta[i] = d;
        const bool in_band = (cur >= cfg_.body_min && cur <= cfg_.body_max) ||
                             (prev >= cfg_.body_min && prev <= cfg_.body_max);
        const bool transient = std::fabs(d) >= cfg_.transient_min;
        if (transient) ++transients;
        // A pixel at cooktop heat in either frame shows the cooktop, not a
        // person, whatever changed there (see the Python).
        const bool hot = cur > cfg_.hot_max || prev > cfg_.hot_max;
        body[i] = cfg_.use_spatial_filter ? (in_band && transient) : transient;
        if (body[i] && hot) {
            ++excluded;
            body[i] = false;
        }
        if (body[i]) ++n;
        if (in_band) {
            const float ad = std::fabs(d);
            if (!any_in_band || ad > peak_dt) peak_dt = ad;
            any_in_band = true;
        }
    }
    std::copy(sm, sm + kPixels, prev_);

    // A frame where more than max_pixels changed is a corrupted read, not a
    // person (see the Python): counted before the exclusion, nothing counts.
    last_garbage = transients > cfg_.max_pixels;
    if (last_garbage) {
        std::fill(body, body + kPixels, false);
        n = 0;
        excluded = 0;
    }

    last_pixel_count = n;
    last_excluded_count = excluded;
    last_peak_dt = any_in_band ? peak_dt : 0.0f;

    if (n < cfg_.min_pixels) {
        hist_len_ = 0;
        hist_head_ = 0;
        has_centroid = false;
        last_displacement = 0.0;
        return false;
    }

    // Weighted centroid. numpy: ys/xs are int64 and w is float32 |delta|, so
    // ys*w promotes to float64 — but w.sum() stays FLOAT32. Accumulate the
    // weight total in float32 to match; doing it in double drifts the centroid
    // by ~1e-5 px, which is meaningless physically but breaks the difftest.
    float wsum32 = 0.0f;
    double sy = 0.0, sx = 0.0;
    for (int i = 0; i < kPixels; ++i) {
        if (!body[i]) continue;
        const float w32 = std::fabs(delta[i]);
        const double w = static_cast<double>(w32);
        wsum32 += w32;
        sy += static_cast<double>(i / kCols) * w;
        sx += static_cast<double>(i % kCols) * w;
    }
    const double wsum = static_cast<double>(wsum32);
    const double cy = sy / wsum;
    const double cx = sx / wsum;
    has_centroid = true;
    centroid_row = cy;
    centroid_col = cx;
    pushHistory(cy, cx);

    if (hist_len_ < 3) {
        last_displacement = 0.0;
        return false;
    }

    double path = 0.0;
    for (int k = 1; k < hist_len_; ++k) {
        const int a = (hist_head_ + k - 1) % cfg_.history;
        const int b = (hist_head_ + k) % cfg_.history;
        path += std::hypot(hist_r_[b] - hist_r_[a], hist_c_[b] - hist_c_[a]);
    }
    last_displacement = path;
    return path > cfg_.displacement_px;
}

}  // namespace sd

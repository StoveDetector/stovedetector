#include "thermal_motion.h"

#include <algorithm>
#include <cmath>

namespace sd {

ThermalMotionDetector::ThermalMotionDetector(const MotionConfig& cfg) : cfg_(cfg) {
    if (cfg_.history > 16) cfg_.history = 16;
    if (cfg_.history < 1) cfg_.history = 1;
    std::fill(prev_delta_, prev_delta_ + kPixels, 0.0f);
    std::fill(flutter_, flutter_ + kPixels, 0.0f);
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
    // 4-tap Haar difference on 2-tap Nyquist-notched frames:
    //   sm[n] = 0.5 * (frame[n] + frame[n-1])
    //   d[n]  = sm[n] - sm[n-2] = 0.5*(x[n] + x[n-1]) - 0.5*(x[n-2] + x[n-3])
    // Places an exact zero at fs/2 (cancelling MLX90640 sub-page chessboard
    // flicker) and cuts white noise by 30% vs raw diffs while preserving 100%
    // step-edge gain (unlike 1-step sm[n]-sm[n-1], which halved low-contrast
    // hand steps on warmed ~30 C cooktops).
    if (seen_ == 0) {
        std::copy(frame, frame + kPixels, raw_prev_);
        seen_ = 1;
        return false;
    }
    if (seen_ == 1) {
        for (int i = 0; i < kPixels; ++i) {
            prev2_[i] = 0.5f * (frame[i] + raw_prev_[i]);
            raw_prev_[i] = frame[i];
        }
        seen_ = 2;
        return false;
    }
    if (seen_ == 2) {
        for (int i = 0; i < kPixels; ++i) {
            prev_[i] = 0.5f * (frame[i] + raw_prev_[i]);
            raw_prev_[i] = frame[i];
        }
        seen_ = 3;
        return false;
    }

    float* const delta = delta_buf_;
    float* const d1_arr = d1_buf_;
    bool* const body = body_buf_;
    bool any_in_band = false;
    float peak_dt = 0.0f;
    int n = 0;
    int excluded = 0;
    int flutter_excluded = 0;
    int transients = 0;

    for (int i = 0; i < kPixels; ++i) {
        const float raw = frame[i];
        const float cur = 0.5f * (raw + raw_prev_[i]);
        raw_prev_[i] = raw;
        const float prev1 = prev_[i];
        const float prev2 = prev2_[i];
        prev2_[i] = prev1;
        prev_[i] = cur;
        const float d = cur - prev2;  // 4-tap Haar step (full step gain, exact Nyquist zero)
        delta[i] = d;
        d1_arr[i] = cur - prev1;      // 1-frame smoothed delta for high-freq flutter EMA
        const bool in_band = (cur >= cfg_.body_min && cur <= cfg_.body_max) ||
                             (prev2 >= cfg_.body_min && prev2 <= cfg_.body_max);
        const bool transient = std::fabs(d) >= cfg_.transient_min;
        if (transient) ++transients;
        // A pixel at cooktop heat in either endpoint shows the cooktop, not a
        // person, whatever changed there (see the Python).
        const bool hot = cur > cfg_.hot_max || prev2 > cfg_.hot_max;
        body[i] = cfg_.use_spatial_filter ? (in_band && transient) : transient;
        if (body[i] && hot) {
            ++excluded;
            body[i] = false;
        }
        if (in_band) {
            const float ad = std::fabs(d);
            if (!any_in_band || ad > peak_dt) peak_dt = ad;
            any_in_band = true;
        }
    }

    // A frame where more than max_pixels changed is a corrupted read, not a
    // person (see the Python): counted before the exclusion, nothing counts.
    last_garbage = transients > cfg_.max_pixels;
    if (last_garbage) {
        std::fill(body, body + kPixels, false);
        n = 0;
        excluded = 0;
    } else {
        // Update per-pixel high-frequency flutter EMA on valid frames only.
        // Back-to-back sign reversals on 1-frame smoothed delta (d1 * prev_delta < 0)
        // are near zero on monotonic human entry/exit edges, but build up rapidly
        // on turbulent steam, hood-fan drafts, and hot-air vent plumes.
        const float alpha = cfg_.flutter_alpha;
        const bool gate_on = cfg_.flutter_max > 0.0f;
        for (int i = 0; i < kPixels; ++i) {
            const float d1 = d1_arr[i];
            const float pd = prev_delta_[i];
            const float rev = (d1 * pd < 0.0f) ? std::min(std::fabs(d1), std::fabs(pd)) : 0.0f;
            flutter_[i] += alpha * (rev - flutter_[i]);
            prev_delta_[i] = d1;
            if (body[i]) {
                if (gate_on && flutter_[i] >= cfg_.flutter_max) {
                    ++flutter_excluded;
                    body[i] = false;
                } else {
                    ++n;
                }
            }
        }
    }

    last_pixel_count = n;
    last_excluded_count = excluded;
    last_flutter_excluded_count = flutter_excluded;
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

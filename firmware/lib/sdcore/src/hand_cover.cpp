#include "hand_cover.h"

#include <algorithm>

namespace sd {

namespace {
// Half-degree bins from -10 C up: 128 bins reach 54 C, which is past anything
// that can pass as a hand; hotter pixels land in the last bin.
constexpr float kLow = -10.0f, kBin = 0.5f;
constexpr int kBins = 128;
// Central 14x20 optical aperture (rows 5..18, cols 6..25 = 280 px): covered by
// a palm held 1-4 inches in front of the 110x75 deg lens even when outer
// corners still see room wall or an active burner edge.
constexpr int kCenterR0 = 5, kCenterR1 = 18;
constexpr int kCenterC0 = 6, kCenterC1 = 25;
constexpr int kCenterPixels = (kCenterR1 - kCenterR0 + 1) * (kCenterC1 - kCenterC0 + 1);
}  // namespace

HandCover::HandCover(const HandCoverConfig& c) : cfg(c) {}

float HandCover::percentile(const uint16_t* hist, int total, float frac) {
    const int want = (int)(frac * (float)total);
    int seen = 0;
    for (int i = 0; i < kBins; ++i) {
        seen += hist[i];
        if (seen > want) return kLow + ((float)i + 0.5f) * kBin;
    }
    return kLow + (float)kBins * kBin;
}

HandEvent HandCover::update(const float* frame, double now) {
    for (int i = 0; i < kBins; ++i) {
        hist_[i] = 0;
        center_hist_[i] = 0;
    }
    for (int r = 0; r < kRows; ++r) {
        const bool in_r = (r >= kCenterR0 && r <= kCenterR1);
        for (int c = 0; c < kCols; ++c) {
            const float t = frame[r * kCols + c];
            int b = (t != t) ? 0 : (int)((t - kLow) / kBin);  // NaN counts as cold: never helps a cover
            if (b < 0) b = 0;
            if (b >= kBins) b = kBins - 1;
            ++hist_[b];
            if (in_r && c >= kCenterC0 && c <= kCenterC1) ++center_hist_[b];
        }
    }

    const float p40 = percentile(hist_, kPixels, 0.40f);
    if (!has_base_) {
        has_base_ = true;
        base_ = p40;
        last_now_ = now;
    }
    const double dt = (last_now_ >= 0.0 && now > last_now_) ? std::min(1.0, now - last_now_) : 0.25;
    last_now_ = now;

    const float lo = base_ + cfg.rise_c;
    const float hi = cfg.max_c;
    int skin_px = 0;
    for (int i = 0; i < kPixels; ++i) {
        const float t = frame[i];
        if (t >= lo && t <= hi) ++skin_px;
    }

    const float cp20 = percentile(center_hist_, kCenterPixels, 0.20f);
    const float cp85 = percentile(center_hist_, kCenterPixels, 0.85f);
    cover_ = ((float)skin_px >= cfg.min_skin_frac * (float)kPixels) &&
             (cp20 >= lo) && (cp85 <= hi) && (cp85 - cp20 <= cfg.spread_c);

    if (!cover_) {
        if (p40 < base_) {
            base_ += cfg.baseline_down_alpha * (p40 - base_);
        } else if (now - last_cover_ > cfg.settle_s) {
            const float max_up = cfg.max_base_rate_c * (float)dt;
            base_ += std::min(max_up, cfg.baseline_alpha * (p40 - base_));
        }
    }

    if (cover_) {
        if (cover_start_ < 0.0) {
            cover_start_ = now;
            next_step_ = now + cfg.hold_s;
            hold_steps_ = 0;
        }
        last_cover_ = now;
        if (now + 1e-6 >= next_step_) {
            next_step_ += cfg.hold_s;
            ++hold_steps_;
            return HandEvent::Step;
        }
    } else if (cover_start_ >= 0.0 && now - last_cover_ > cfg.gap_s) {
        // A cover has just ended: was it a tap, and the second of two?
        const double start = cover_start_;
        cover_start_ = -1.0;
        hold_steps_ = 0;
        if (last_cover_ - start > cfg.tap_max_s) {
            first_tap_ = -1e9;  // a hold, not a tap
        } else if (start - first_tap_ <= cfg.tap_window_s) {
            first_tap_ = -1e9;
            return HandEvent::Clear;
        } else {
            first_tap_ = start;
        }
    }
    return HandEvent::None;
}

}  // namespace sd

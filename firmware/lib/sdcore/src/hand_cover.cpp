#include "hand_cover.h"

namespace sd {

namespace {
// Half-degree bins from -10 C up: 128 bins reach 54 C, which is past anything
// that can pass as a hand; hotter pixels land in the last bin.
constexpr float kLow = -10.0f, kBin = 0.5f;
constexpr int kBins = 128;
}  // namespace

HandCover::HandCover(const HandCoverConfig& c) : cfg(c) {}

float HandCover::percentile(float frac) const {
    const int want = (int)(frac * kPixels);
    int seen = 0;
    for (int i = 0; i < kBins; ++i) {
        seen += hist_[i];
        if (seen > want) return kLow + (i + 0.5f) * kBin;
    }
    return kLow + kBins * kBin;
}

HandEvent HandCover::update(const float* frame, double now) {
    for (int& h : hist_) h = 0;
    for (int i = 0; i < kPixels; ++i) {
        const float t = frame[i];
        int b = t != t ? 0 : (int)((t - kLow) / kBin);  // NaN counts as cold: never helps a cover
        if (b < 0) b = 0;
        if (b >= kBins) b = kBins - 1;
        ++hist_[b];
    }
    const float p10 = percentile(0.10f), p50 = percentile(0.50f), p90 = percentile(0.90f);

    if (!has_base_) {
        has_base_ = true;
        base_ = p50;
    }
    cover_ = p10 >= base_ + cfg.rise_c && p90 <= cfg.max_c && p90 - p10 <= cfg.spread_c;

    if (!cover_ && now - last_cover_ > cfg.settle_s) base_ += cfg.baseline_alpha * (p50 - base_);

    if (cover_) {
        if (cover_start_ < 0) {
            cover_start_ = now;
            next_step_ = now + cfg.hold_s;
            hold_steps_ = 0;
        }
        last_cover_ = now;
        if (now >= next_step_) {
            next_step_ += cfg.hold_s;
            ++hold_steps_;
            return HandEvent::Step;
        }
    } else if (cover_start_ >= 0 && now - last_cover_ > cfg.gap_s) {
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

#include "frame.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sd {

namespace {

// numpy np.pad(mode="edge") index clamp.
inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// np.median on a flat array: mean of the two middle values for even counts.
// Sorts v[0..n) in place.
float medianOf(float* v, int n) {
    if (n == 0) return 22.0f;
    std::sort(v, v + n);
    if (n % 2 == 1) return v[n / 2];
    // numpy computes the mean in float64 then the result is cast by np.where
    // into float32 — do the same arithmetic.
    return static_cast<float>((static_cast<double>(v[n / 2 - 1]) + static_cast<double>(v[n / 2])) / 2.0);
}

void neighbourhood(const float* f, int r, int c, float out[9]) {
    int k = 0;
    for (int i = -1; i <= 1; ++i)
        for (int j = -1; j <= 1; ++j)
            out[k++] = f[clampi(r + i, 0, kRows - 1) * kCols + clampi(c + j, 0, kCols - 1)];
}

}  // namespace

int sanitizeFrame(float* frame) {
    // One scratch frame for both stages, on the stack: first the good pixels
    // (sorted for the stage-1 median), then the stage-1 snapshot for stage 2.
    // It used to be a heap vector; a malloc that fails here — because the
    // network task is mid-download, say — would abort the safety task and
    // reboot the unit, resetting the unattended-stove timer.
    float snap[kPixels];

    // Stage 1: hard floor/ceiling (and non-finite) -> median of good pixels.
    int n_good = 0;
    bool any_bad = false;
    for (int i = 0; i < kPixels; ++i) {
        const float v = frame[i];
        if (v > 700.0f || v < -50.0f || !std::isfinite(v)) {
            any_bad = true;
        } else {
            snap[n_good++] = v;
        }
    }
    if (any_bad) {
        const float fill = medianOf(snap, n_good);
        for (int i = 0; i < kPixels; ++i) {
            const float v = frame[i];
            if (v > 700.0f || v < -50.0f || !std::isfinite(v)) frame[i] = fill;
        }
    }

    // Stage 2: isolated spikes. Decide on the stage-1 frame, then write, exactly
    // like the vectorised numpy (np.where builds a new array from the old one).
    std::copy(frame, frame + kPixels, snap);
    int spikes = 0;
    float nb[9];
    for (int r = 0; r < kRows; ++r) {
        for (int c = 0; c < kCols; ++c) {
            neighbourhood(snap, r, c, nb);
            std::sort(nb, nb + 9);
            const float second_highest = nb[7];
            const float gap = snap[r * kCols + c] - second_highest;
            if (gap > 150.0f) {
                frame[r * kCols + c] = nb[4];  // 3x3 median (np.median of 9 = 5th value)
                ++spikes;
            }
        }
    }
    return spikes;
}

void buildMask(const std::vector<MaskRect>& rects, bool* mask) {
    buildMask(rects.data(), (int)rects.size(), mask);
}

void buildMask(const MaskRect* rects, int n, bool* mask) {
    std::fill(mask, mask + kPixels, false);
    for (int i = 0; i < n; ++i) {
        const MaskRect& rect = rects[i];
        int r1 = rect.r1, r2 = rect.r2, c1 = rect.c1, c2 = rect.c2;
        if (r2 < r1) std::swap(r1, r2);
        if (c2 < c1) std::swap(c1, c2);
        r1 = std::max(0, r1);
        r2 = std::min(kRows - 1, r2);
        c1 = std::max(0, c1);
        c2 = std::min(kCols - 1, c2);
        if (r1 > r2 || c1 > c2) continue;
        for (int r = r1; r <= r2; ++r)
            for (int c = c1; c <= c2; ++c) mask[r * kCols + c] = true;
    }
}

int maskedCount(const MaskRect* rects, int n) {
    bool m[kPixels];
    buildMask(rects, n, m);
    int count = 0;
    for (int i = 0; i < kPixels; ++i) count += m[i];
    return count;
}

bool maskedMax(const float* frame, const bool* mask, float* out_temp, int* out_row, int* out_col) {
    int best = -1;
    float best_val = -std::numeric_limits<float>::infinity();
    for (int i = 0; i < kPixels; ++i) {
        if (mask && mask[i]) continue;
        // np.argmax returns the FIRST maximum in row-major order.
        if (best < 0 || frame[i] > best_val) {
            best = i;
            best_val = frame[i];
        }
    }
    if (best < 0 || !std::isfinite(best_val)) return false;
    *out_temp = best_val;
    *out_row = best / kCols;
    *out_col = best % kCols;
    return true;
}

bool SecondaryHotSpot::find(const float* frame, const bool* mask, int r1, int c1,
                            float cut_c, int min_dist_px, float* out_temp, int* out_row, int* out_col) {
    if (r1 < 0 || r1 >= kRows || c1 < 0 || c1 >= kCols) return false;
    std::fill(vis_, vis_ + kPixels, false);
    int head = 0, tail = 0;
    const uint16_t start = static_cast<uint16_t>(r1 * kCols + c1);
    vis_[start] = true;
    queue_[tail++] = start;
    while (head < tail) {
        const int idx = queue_[head++];
        const int r = idx / kCols;
        const int c = idx % kCols;
        for (int dr = -1; dr <= 1; ++dr) {
            const int nr = r + dr;
            if (nr < 0 || nr >= kRows) continue;
            for (int dc = -1; dc <= 1; ++dc) {
                const int nc = c + dc;
                if (nc < 0 || nc >= kCols) continue;
                const int nidx = nr * kCols + nc;
                if (vis_[nidx] || (mask && mask[nidx])) continue;
                if (frame[nidx] >= cut_c) {
                    vis_[nidx] = true;
                    queue_[tail++] = static_cast<uint16_t>(nidx);
                }
            }
        }
    }
    const int min_d2 = min_dist_px * min_dist_px;
    int best = -1;
    float best_val = -std::numeric_limits<float>::infinity();
    for (int i = 0; i < kPixels; ++i) {
        if (vis_[i] || (mask && mask[i])) continue;
        const int dr = (i / kCols) - r1;
        const int dc = (i % kCols) - c1;
        if (dr * dr + dc * dc < min_d2) continue;
        if (best < 0 || frame[i] > best_val) {
            best = i;
            best_val = frame[i];
        }
    }
    if (best < 0 || !std::isfinite(best_val)) return false;
    *out_temp = best_val;
    *out_row = best / kCols;
    *out_col = best % kCols;
    return true;
}

bool MaskGuard::update(const float* frame, const bool* mask, double now, float* out_temp, int* out_row,
                       int* out_col) {
    float masked_hot = -std::numeric_limits<float>::infinity();
    if (mask) {
        for (int i = 0; i < kPixels; ++i)
            if (mask[i] && frame[i] > masked_hot) masked_hot = frame[i];
    }
    if (masked_hot >= kMaskLimitC) {
        engaged_ = true;
        cool_since_ = -1;
    } else if (engaged_) {
        if (masked_hot >= kMaskReleaseC) {
            cool_since_ = -1;
        } else if (cool_since_ < 0) {
            cool_since_ = now;
        } else if (now - cool_since_ >= kMaskReleaseS) {
            engaged_ = false;
            cool_since_ = -1;
        }
    }
    return maskedMax(frame, engaged_ ? nullptr : mask, out_temp, out_row, out_col);
}

bool AlarmInput::update(const float* frame, const bool* mask, double now, float* out_temp, int* out_row,
                        int* out_col) {
    const bool ok = guard_.update(frame, mask, now, out_temp, out_row, out_col);
    bool ignored[kPixels];  // on the stack: no heap on the alarm path
    for (int i = 0; i < kPixels; ++i) ignored[i] = !guard_.engaged() && mask && mask[i];
    changed_ = false;
    if (have_ignored_ && !std::equal(ignored, ignored + kPixels, ignored_)) {
        // Only a switch that moves the reading matters: what would the
        // previous frame's pixels read now?
        float before;
        int r, c;
        const bool had = maskedMax(frame, ignored_, &before, &r, &c);
        changed_ = ok && (!had || before != *out_temp);
    }
    std::copy(ignored, ignored + kPixels, ignored_);
    have_ignored_ = true;
    return ok;
}

float frameMedian(const float* frame) {
    float scratch[kPixels];  // on the stack: no heap on the alarm path
    std::copy(frame, frame + kPixels, scratch);
    std::nth_element(scratch, scratch + kPixels / 2, scratch + kPixels);
    return scratch[kPixels / 2];
}

}  // namespace sd

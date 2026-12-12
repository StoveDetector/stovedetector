// StoveDetector — thermal frame sanitization, pixel masking, and MaskGuard.
//
// Frames are 24 rows x 32 cols, row-major, vertically flipped to match the
// mounted sensor orientation. Allocation-free for Core 1 safety execution.
#pragma once

#include <cstdint>
#include <vector>

#include "thermal_observer.h"

namespace sd {

constexpr int kRows = 24;
constexpr int kCols = 32;
constexpr int kPixels = kRows * kCols;

struct MaskRect {
    int r1, r2, c1, c2;  // inclusive pixel coordinates
};

// Most rects a unit will hold. Bounded so the safety task can keep its own
// copy in a fixed array (no heap on the alarm path) and so a paired chat can't
// grow the NVS masks string without limit.
constexpr int kMaxMasks = 8;

// Replace isolated sensor-glitch pixels without touching real hot surfaces.
// Returns the number of lone spikes filtered (hard out-of-range pixels are
// replaced silently, as in the Python). Allocation-free: it runs in the safety
// task, where a failed allocation is a dead alarm.
int sanitizeFrame(float* frame);

// True = pixel masked (ignored). Out-of-range rects are clamped; r1>r2 swapped.
// The pointer form is what the safety task uses (fixed array, no heap); the
// vector form is a convenience for callers that already hold one.
void buildMask(const MaskRect* rects, int n, bool* mask);
void buildMask(const std::vector<MaskRect>& rects, bool* mask);

// Pixels the rects cover together (overlaps counted once), for the coverage cap.
int maskedCount(const MaskRect* rects, int n);
inline int maskedCount(const std::vector<MaskRect>& rects) { return maskedCount(rects.data(), (int)rects.size()); }

// Hottest unmasked pixel. Returns false when every pixel is masked (Python: nan).
bool maskedMax(const float* frame, const bool* mask, float* out_temp, int* out_row, int* out_col);

// Hottest unmasked pixel outside the primary hot spot's connected island
// (>= cut_c) and at least min_dist_px away from (r1, c1), so a hotter cooling
// burner never masks a cooler active burner on another spot. Scratch arrays
// live in the object (static BSS on ESP32): zero heap, zero stack.
class SecondaryHotSpot {
public:
    bool find(const float* frame, const bool* mask, int r1, int c1,
              float cut_c, int min_dist_px, float* out_temp, int* out_row, int* out_col);

private:
    uint16_t queue_[kPixels];
    bool vis_[kPixels];
};

// The frame's median pixel: "the room" for the oven watch (OvenWatch, OvenRule)
// and the long-warm notice. Allocation-free (a frame-sized copy on the stack).
float frameMedian(const float* frame);

// An ignored area is not blind. A masked pixel at flame or scorching-pan level
// counts toward the alarm again: from then on the alarm sees the hottest pixel
// of the WHOLE frame, masked or not, until every masked pixel has stayed below
// kMaskReleaseC for kMaskReleaseS. Why these numbers:
//   - 200 C: cooking oils smoke around 160-230 C and an empty pan on high
//     passes 250 C within minutes; nothing masked legitimately (an oven vent
//     grille, kettle, or warm wall) reads that hot across an entire pixel.
//   - release 50 C lower and only after 2 min: hysteresis keeps a pan near
//     the limit from flipping what the alarm watches every few seconds.
// Allocation-free; tested by firmware/test/run.py.
constexpr float kMaskLimitC = 200.0f;
constexpr float kMaskReleaseC = 150.0f;
constexpr double kMaskReleaseS = 120.0;

class MaskGuard {
public:
    // The alarm's temperature for this frame and where it is: the hottest
    // unmasked pixel, or while engaged the hottest pixel anywhere. False only
    // when nothing is watched (every pixel masked and not engaged).
    // Allocation-free: runs in the safety task.
    bool update(const float* frame, const bool* mask, double now, float* out_temp, int* out_row, int* out_col);
    bool engaged() const { return engaged_; }

private:
    bool engaged_ = false;
    double cool_since_ = -1;  // every masked pixel below release since then; -1 = not (yet)
};

// What the alarm watches, frame by frame. It wraps MaskGuard and notices when
// the watched pixels change: bake mode starting or ending (the oven's spot
// ignored or not), the guard engaging or letting go, the owner's areas or the
// oven's spot edited. If that switch moves the reading (say the oven's spot
// held the hottest pixel and the burner left on is cooler), changed() is true
// for that frame, and stepTimer() re-bases the timer on the new reading before
// updating it: the step is not a drop in heat, so it neither restarts the
// countdown nor holds it as "cooling". A switch that leaves the reading where
// it was changes nothing. Allocation-free: runs in the safety task.
class AlarmInput {
public:
    // Same contract as MaskGuard::update. mask: the areas ignored this frame
    // (the owner's, plus the oven's spot while baking); nullptr for none.
    bool update(const float* frame, const bool* mask, double now, float* out_temp, int* out_row, int* out_col);
    bool changed() const { return changed_; }
    bool guarding() const { return guard_.engaged(); }

private:
    MaskGuard guard_;
    bool ignored_[kPixels] = {};  // what the previous frame ignored
    bool have_ignored_ = false;
    bool changed_ = false;
};

// One frame into the observer, as the safety task runs it: initState on the
// first frame, then rebase (only when the watched pixels changed the
// reading) and update. Returns the new `initialized`.
template <typename Input>
inline bool stepObserver(ThermalObserver& obs, const Input& in, bool initialized, float temp, double now) {
    if (!initialized) {
        obs.initState(temp, now);
        return true;
    }
    if (in.changed()) obs.rebase(temp, now);
    obs.update(temp, now);
    return true;
}

}  // namespace sd

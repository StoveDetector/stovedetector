// Unit tests for sdcore frame sanitization, MaskGuard, AlarmInput,
// ThermalMotionDetector, HandCover, and FlaggedPixels.
#include <cassert>
#include <cmath>
#include <cstdio>

#include "flagged_pixels.h"
#include "frame.h"
#include "hand_cover.h"
#include "thermal_motion.h"
#include "thermal_observer.h"

static void fillFrame(float* f, float v) {
    for (int i = 0; i < sd::kPixels; ++i) f[i] = v;
}

static void testSanitizeAndMaskGuard() {
    float f[sd::kPixels];
    fillFrame(f, 22.0f);
    f[5 * sd::kCols + 5] = 999.0f;  // impossible glitch -> replaced by median
    sd::sanitizeFrame(f);
    assert(std::fabs(f[5 * sd::kCols + 5] - 22.0f) < 0.1f);

    // Mask a corner containing a 120 C spot; MaskGuard ignores it below 200 C.
    sd::MaskRect rect{0, 3, 0, 3};
    bool mask[sd::kPixels];
    sd::buildMask(&rect, 1, mask);
    assert(sd::maskedCount(&rect, 1) == 16);

    fillFrame(f, 25.0f);
    f[1 * sd::kCols + 1] = 120.0f;  // inside mask
    f[12 * sd::kCols + 16] = 90.0f; // unmasked burner

    sd::AlarmInput in;
    float hot = 0.0f;
    int r = 0, c = 0;
    assert(in.update(f, mask, 100.0, &hot, &r, &c));
    assert(!in.guarding());
    assert(std::fabs(hot - 90.0f) < 0.01f);

    // Flame-level spike inside mask (>= 200 C) engages MaskGuard override!
    f[1 * sd::kCols + 1] = 225.0f;
    assert(in.update(f, mask, 101.0, &hot, &r, &c));
    assert(in.guarding());
    assert(std::fabs(hot - 225.0f) < 0.01f);
    std::printf("PASS sanitizeFrame + MaskGuard + AlarmInput\n");
}

static void testHandCoverGesture() {
    sd::HandCover hc;
    float f[sd::kPixels];
    fillFrame(f, 22.0f);
    for (int i = 0; i < 40; ++i) {
        assert(hc.update(f, 10.0 + i * 0.25) == sd::HandEvent::None);
    }
    // Hold hand (~34 C uniform) over sensor for 3.25 s -> Step event.
    fillFrame(f, 34.0f);
    bool got_step = false;
    for (int i = 0; i < 16; ++i) {
        if (hc.update(f, 20.0 + i * 0.25) == sd::HandEvent::Step) got_step = true;
    }
    assert(got_step && hc.holdSteps() >= 1);
    std::printf("PASS HandCover snooze gesture\n");
}

static void testThermalMotion() {
    sd::ThermalMotionDetector det;
    float f[sd::kPixels];
    fillFrame(f, 22.0f);
    f[12 * sd::kCols + 16] = 180.0f;  // hot burner excluded
    assert(!det.update(f));

    // Move a warm body-temp (~35 C) blob across several frames -> motion!
    bool detected = false;
    for (int step = 0; step < 6; ++step) {
        fillFrame(f, 22.0f);
        f[12 * sd::kCols + 16] = 180.0f;
        const int col = 4 + step * 2;
        for (int dr = 0; dr < 2; ++dr)
            for (int dc = 0; dc < 2; ++dc) f[(6 + dr) * sd::kCols + (col + dc)] = 35.0f;
        if (det.update(f)) detected = true;
    }
    assert(detected);

    // Alternating Nyquist sub-page checkerboard flicker (+2.0 / -2.0 C every
    // frame -> 4.0 C raw delta > 2.5 C threshold) must be completely cancelled
    // by the 2-tap [0.5, 0.5] Nyquist notch.
    sd::ThermalMotionDetector nyq;
    for (int step = 0; step < 20; ++step) {
        fillFrame(f, 22.0f);
        const float sign = (step % 2 == 0) ? 2.0f : -2.0f;
        for (int r = 4; r < 10; ++r)
            for (int c = 4; c < 10; ++c) f[r * sd::kCols + c] = 22.0f + (((r + c) % 2 == 0) ? sign : -sign);
        assert(!nyq.update(f));
    }
    std::printf("PASS ThermalMotionDetector body tracking, hot-pixel exclusion & Nyquist notch\n");
}

static void testFlaggedPixels() {
    uint16_t eeprom[sd::kPixels];
    for (int i = 0; i < sd::kPixels; ++i) eeprom[i] = 0x0002;  // healthy pixel
    eeprom[10 * sd::kCols + 10] = 0x0001;  // outlier bit set
    sd::FlaggedPixels fp;
    assert(sd::findFlagged(eeprom, &fp));
    assert(fp.n == 1);

    float raw[sd::kPixels];
    fillFrame(raw, 50.0f);
    raw[10 * sd::kCols + 10] = -200.0f;
    sd::correctFlagged(raw, fp);
    assert(std::fabs(raw[10 * sd::kCols + 10] - 50.0f) < 0.01f);
    std::printf("PASS FlaggedPixels factory bad-pixel interpolation\n");
}

int main() {
    testSanitizeAndMaskGuard();
    testHandCoverGesture();
    testThermalMotion();
    testFlaggedPixels();
    return 0;
}

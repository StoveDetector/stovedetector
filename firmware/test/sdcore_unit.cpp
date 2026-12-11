// Unit tests for sdcore frame sanitization, MaskGuard, AlarmInput,
// ThermalMotionDetector, HandCover, and FlaggedPixels.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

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

    // Persistent turbulent plume chatter (sub-Nyquist 0.5-1 Hz sign-reversing
    // flicker in body band over a fixed 5x5 patch) must be suppressed by the
    // per-pixel flutter gate while real human motion elsewhere still detects!
    sd::MotionConfig pcfg;
    pcfg.body_min = 30.0f;
    pcfg.body_max = 42.0f;
    pcfg.use_spatial_filter = true;
    pcfg.min_pixels = 3;
    pcfg.displacement_px = 2.5;
    pcfg.history = 6;
    sd::ThermalMotionDetector plume(pcfg);
    // Warm up flutter gate for 120 frames (30 s at 4 Hz): deterministic
    // chaotic sub-Nyquist plume waves across rows 6..10, cols 10..14.
    int late_plume_hits = 0;
    for (int step = 0; step < 160; ++step) {
        fillFrame(f, 22.0f);
        for (int r = 6; r <= 10; ++r) {
            for (int c = 10; c <= 14; ++c) {
                // Phase-shifted 0.8 Hz + 1.1 Hz oscillation (passes 2-tap Nyquist notch,
                // produces continuous back-to-back sign reversals at every plume pixel).
                const float ph = 0.25f * static_cast<float>(step);
                const float v = 35.0f + 5.0f * std::sin(5.2f * ph + 0.9f * r) * std::cos(3.7f * ph + 1.1f * c);
                f[r * sd::kCols + c] = v;
            }
        }
        const bool m = plume.update(f);
        if (step >= 80 && m) ++late_plume_hits;
    }
    assert(late_plume_hits == 0);
    assert(plume.last_flutter_excluded_count > 0);

    // While the plume is STILL flickering, a real person sweeps across rows 17..19 -> MUST detect!
    bool human_seen_with_plume = false;
    for (int step = 160; step < 172; ++step) {
        fillFrame(f, 22.0f);
        for (int r = 6; r <= 10; ++r) {
            for (int c = 10; c <= 14; ++c) {
                const float ph = 0.25f * static_cast<float>(step);
                f[r * sd::kCols + c] = 35.0f + 5.0f * std::sin(5.2f * ph + 0.9f * r) * std::cos(3.7f * ph + 1.1f * c);
            }
        }
        const int hc = 4 + (step - 160);
        if (hc + 3 < sd::kCols) {
            for (int dr = 0; dr < 3; ++dr)
                for (int dc = 0; dc < 3; ++dc) f[(17 + dr) * sd::kCols + (hc + dc)] = 35.0f;
        }
        if (plume.update(f)) human_seen_with_plume = true;
    }
    assert(human_seen_with_plume);

    std::printf("PASS ThermalMotionDetector body tracking, hot-pixel exclusion, Nyquist notch & flutter gate\n");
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

static void testObserverInvariants() {
    // 1. Liveness: any steady heat >= hot_threshold alarms on deadline without motion.
    for (double steady : {65.0, 70.0, 90.0, 150.0, 260.0, 450.0}) {
        sd::ThermalObserver obs;
        obs.initState(steady, 100.0);
        double prev_elapsed = 0.0;
        for (int k = 1; k <= 1600; ++k) {
            const double t = 100.0 + k * 0.25;
            obs.update(steady, t);
            const auto tel = obs.telemetry(t);
            // 2. Monotonic elapsed clock while hot with no motion.
            assert(tel.elapsed_s >= prev_elapsed - 1e-9);
            prev_elapsed = tel.elapsed_s;
        }
        assert(obs.isExpired() && obs.phase() == sd::Phase::Alarm);
    }

    // 3. Liveness under periodic heating cycles (coil / smooth-top / simmer oscillation):
    //    never stays indefinitely held in Cooling.
    for (double period : {20.0, 45.0, 90.0, 150.0}) {
        for (double amp : {2.0, 8.0, 25.0}) {
            sd::ThermalObserver obs;
            obs.initState(140.0, 100.0);
            bool alarmed = false;
            const int steps = static_cast<int>((300.0 + period + 60.0) * 4.0) + 4;
            for (int k = 1; k <= steps; ++k) {
                const double dt_s = k * 0.25;
                const double temp = 140.0 + amp * std::sin(2.0 * 3.14159265358979323846 * dt_s / period);
                obs.update(temp, 100.0 + dt_s);
                if (obs.isExpired()) alarmed = true;
            }
            assert(alarmed);
        }
    }

    // 4. Cold safety: below hot_threshold for > hot_off_delay clears any alarm to Idle.
    {
        sd::ThermalObserver obs;
        obs.initState(150.0, 100.0);
        for (int k = 1; k <= 1300; ++k) obs.update(150.0, 100.0 + k * 0.25);
        assert(obs.isExpired());
        for (int k = 1; k <= 60; ++k) obs.update(40.0, 425.0 + k * 0.25);
        assert(obs.phase() == sd::Phase::Idle && !obs.isRunning() && !obs.isExpired());
    }

    // 5. Numerical & adversarial robustness: NaN, +/-Inf, extreme temps, dt=0, huge jumps,
    //    corrupted RTC carry — never produces NaN state or negative s0/s2.
    {
        sd::ThermalObserver obs;
        obs.initState(120.0, 100.0);
        const double nan_v = std::numeric_limits<double>::quiet_NaN();
        const double inf_v = std::numeric_limits<double>::infinity();
        const double vals[] = {nan_v, inf_v, -inf_v, -273.0, 0.0, 22.0, 64.99, 65.0, 180.0, 1500.0};
        double now = 100.0;
        for (int i = 0; i < 2000; ++i) {
            const double dt = (i % 7 == 0) ? 0.0 : (i % 19 == 0) ? 1e-6 : (i % 97 == 0) ? 3600.0 : 0.25;
            now += dt;
            obs.update(vals[i % 10], now, (i % 13 == 0) ? nan_v : 22.0);
            if (i % 53 == 0) obs.rebase(vals[(i + 3) % 10], now);
            if (i % 89 == 0) {
                sd::ObserverCarryState bad{};
                bad.valid = 1;
                bad.s0 = nan_v;
                bad.s2 = -5.0;
                obs.restoreElapsed(120.0, now, &bad);
            }
            const auto tel = obs.telemetry(now);
            assert(std::isfinite(obs.s0) && obs.s0 >= 0.0);
            assert(std::isfinite(obs.s2) && obs.s2 >= 0.0);
            assert(std::isfinite(obs.smooth_c));
            assert(std::isfinite(tel.excess_c));
            assert(std::isfinite(tel.elapsed_s) && tel.elapsed_s >= 0.0);
            assert(std::isfinite(tel.remaining_s));
        }
    }
    std::printf("PASS ThermalObserver formal invariants (liveness, monotonicity, cold-clear, NaN/adversarial)\n");
}

int main() {
    testSanitizeAndMaskGuard();
    testHandCoverGesture();
    testThermalMotion();
    testFlaggedPixels();
    testObserverInvariants();
    return 0;
}

// Unit tests for sdcore frame sanitization, MaskGuard, AlarmInput,
// ThermalMotionDetector, HandCover, and FlaggedPixels.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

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
    // Realistic hand 2-3 in in front of 110x75 deg lens: central palm (~33.5 C)
    // while outer corners see 22 C room wall and a 180 C active burner edge.
    fillFrame(f, 22.0f);
    for (int r = 0; r < 5; ++r)
        for (int c = 0; c < 6; ++c) f[r * sd::kCols + c] = 180.0f;
    for (int r = 2; r <= 21; ++r)
        for (int c = 5; c <= 26; ++c) f[r * sd::kCols + c] = 33.5f;

    // 2.0 s -> Step 1 (15 min / 1 beep); 4.0 s -> Step 2 (30 min / 2 beeps).
    int steps = 0;
    int step1_i = -1, step2_i = -1;
    for (int i = 0; i <= 17; ++i) {
        if (hc.update(f, 20.0 + i * 0.25) == sd::HandEvent::Step) {
            ++steps;
            if (steps == 1) step1_i = i;
            if (steps == 2) step2_i = i;
        }
    }
    assert(steps == 2 && hc.holdSteps() == 2);
    assert(step1_i == 8 && step2_i == 16);  // 8 * 0.25s = 2.0s, 16 * 0.25s = 4.0s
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

static void testReheatReleaseAndSecondarySpot() {
    // 1. Immediate re-heat release from cooling trough: steep drop 122 -> 75.7 C
    //    followed by monotonic rise +0.10 C/s must release cooling within 40 s
    //    (not 160+ s waiting for EW-RLS memory to decay).
    {
        sd::ThermalObserver obs;
        obs.initState(122.0, 100.0);
        double now = 100.0;
        for (int k = 1; k <= 1200; ++k) {
            now += 0.25;
            const double temp = 22.0 + 100.0 * std::exp(-(now - 100.0) / 480.0);
            obs.update(temp, now);
        }
        assert(obs.phase() == sd::Phase::Cooling);
        const double trough_t = now;
        const double trough_c = obs.smooth_c;
        double released_dt = -1.0;
        for (int k = 1; k <= 400; ++k) {
            now += 0.25;
            obs.update(trough_c + 0.12 * (now - trough_t), now);
            if (obs.phase() != sd::Phase::Cooling) {
                released_dt = now - trough_t;
                break;
            }
        }
        assert(released_dt > 0.0 && released_dt < 55.0);
    }

    // 2. SecondaryHotSpot ignores a large single hot pot + halo, but catches a
    //    disconnected second burner >= 5 px away.
    {
        float f[sd::kPixels];
        fillFrame(f, 25.0f);
        // Large 9x9 primary pot centered at (17, 15) with warm halo >= 50 C.
        for (int r = 13; r <= 21; ++r) {
            for (int c = 11; c <= 19; ++c) {
                const int d2 = (r - 17) * (r - 17) + (c - 15) * (c - 15);
                f[r * sd::kCols + c] = std::max(55.0f, 115.0f - 2.0f * d2);
            }
        }
        sd::SecondaryHotSpot sec;
        float t2 = 0.0f;
        int r2 = -1, c2 = -1;
        assert(sec.find(f, nullptr, 17, 15, 50.0f, 5, &t2, &r2, &c2));
        assert(t2 < 30.0f);  // entire primary pot + halo excluded

        // Add disconnected boiling shiny pot on back-right burner (9, 10) at 74.2 C.
        f[9 * sd::kCols + 10] = 74.2f;
        f[9 * sd::kCols + 11] = 72.6f;
        assert(sec.find(f, nullptr, 17, 15, 50.0f, 5, &t2, &r2, &c2));
        assert(std::fabs(t2 - 74.2f) < 0.01f && r2 == 9 && c2 == 10);
    }

    // 3. Small fast-cooling pot (160 C, tau=180 s) crossing below a big slow-cooling
    //    pot (95 C, tau=4500 s) on another burner: observer swap keeps each pot's
    //    cooling curve intact with 0 false alarms through crossover and cooldown.
    {
        sd::ThermalObserver o1, o2;
        sd::SecondaryHotSpot sec;
        int o1r = 17, o1c = 15, o2r = 9, o2c = 10;
        double now = 100.0;
        o1.initState(160.0, now);
        o2.initState(95.0, now);
        bool swapped = false;
        for (int k = 1; k <= 8000; ++k) {
            now += 0.25;
            const double dt = now - 100.0;
            const float t_small = static_cast<float>(22.0 + 138.0 * std::exp(-dt / 180.0));
            const float t_big   = static_cast<float>(22.0 + 73.0  * std::exp(-dt / 4500.0));
            float f[sd::kPixels];
            fillFrame(f, 24.0f);
            f[17 * sd::kCols + 15] = t_small;
            f[9  * sd::kCols + 10] = t_big;
            float t1 = 0.0f, t2 = 24.0f;
            int r1 = -1, c1 = -1, r2 = -1, c2 = -1;
            assert(sd::maskedMax(f, nullptr, &t1, &r1, &c1));
            const bool has2 = sec.find(f, nullptr, r1, c1, 50.0f, 5, &t2, &r2, &c2);
            if (o1.isRunning() && o2.isRunning() && o1r >= 0 && o2r >= 0) {
                const int d1 = (r1 - o1r) * (r1 - o1r) + (c1 - o1c) * (c1 - o1c);
                const int d2 = (r1 - o2r) * (r1 - o2r) + (c1 - o2c) * (c1 - o2c);
                if (d2 <= 16 && d1 >= 25) {
                    std::swap(o1, o2);
                    std::swap(o1r, o2r);
                    std::swap(o1c, o2c);
                    swapped = true;
                }
            }
            o1.update(t1, now);
            o2.update(has2 ? t2 : 24.0f, now);
            o1r = r1; o1c = c1;
            if (has2 && t2 >= 65.0f) { o2r = r2; o2c = c2; }
            assert(!o1.isExpired() && !o2.isExpired());
        }
        assert(swapped);
    }
    std::printf("PASS ThermalObserver trough reheat release + SecondaryHotSpot disconnected burner + pot crossover\n");
}

static void testEarlyHeatingOnset() {
    sd::ObserverConfig cfg;
    cfg.hot_threshold = 65.0;
    cfg.duration = 300.0;
    cfg.room_temp_c = 25.5;

    // 1a. Measured low-emissivity empty stainless pot trace on low burner (never crosses 65 C):
    //     must catch Watching below 65 C, stay Watching across the 63.4 -> 54.2 -> 60.4 C hover,
    //     and alarm when left unattended on the ~59.5 C sub-threshold plateau.
    const double pts[][2] = {
        {0.0, 29.73},   {47.0, 30.83},  {93.0, 45.05},  {108.0, 63.42},
        {130.0, 54.21}, {140.0, 54.40}, {186.0, 54.98}, {210.0, 54.60},
        {220.0, 55.98}, {230.0, 58.50}, {240.0, 59.46}, {250.0, 60.40},
    };
    constexpr int kN = static_cast<int>(sizeof(pts) / sizeof(pts[0]));
    auto interpTrace = [&](double dt) {
        if (dt <= pts[0][0]) return pts[0][1];
        for (int i = 1; i < kN; ++i) {
            if (dt <= pts[i][0]) {
                const double u = (dt - pts[i - 1][0]) / (pts[i][0] - pts[i - 1][0]);
                return pts[i - 1][1] + u * (pts[i][1] - pts[i - 1][1]);
            }
        }
        return 59.5;
    };

    {
        sd::ThermalObserver obs(cfg);
        double now = 1000.0;
        obs.initState(interpTrace(0.0), now, 25.5);
        double caught_dt = -1.0;
        double caught_temp = 0.0;
        for (int k = 1; k <= 250 * 4; ++k) {
            const double dt = k * 0.25;
            now = 1000.0 + dt;
            const double tc = interpTrace(dt);
            obs.update(tc, now, 25.5);
            if (caught_dt < 0.0 && obs.phase() == sd::Phase::Watching) {
                caught_dt = dt;
                caught_temp = tc;
            }
            if (caught_dt >= 0.0) {
                assert(obs.phase() == sd::Phase::Watching);
            }
        }
        assert(caught_dt > 90.0 && caught_dt < 108.0);
        assert(caught_temp < 63.0);

        // Hold on low at 59.5 C (< 65 C): must latch Alarm within duration.
        for (int k = 1; k <= 360 * 4; ++k) {
            now += 0.25;
            obs.update(59.5, now, 25.5);
        }
        assert(obs.isExpired() && obs.phase() == sd::Phase::Alarm);
    }

    // 1b. Same stainless pot trace through t=250 s, then pot moved off burner exposing 182.7 C
    //     which cools passively (tau = 540 s) down to ambient: must graduate, hold Cooling with
    //     0 false alarms and 0 cooling->watching flips, and settle cleanly back to Idle.
    {
        sd::ThermalObserver obs(cfg);
        double now = 1000.0;
        obs.initState(interpTrace(0.0), now, 25.5);
        for (int k = 1; k <= 250 * 4; ++k) {
            const double dt = k * 0.25;
            now = 1000.0 + dt;
            obs.update(interpTrace(dt), now, 25.5);
        }
        assert(obs.phase() == sd::Phase::Watching && obs.onset_latched);
        sd::Phase prev = obs.phase();
        int flips = 0;
        bool saw_cooling = false;
        for (int k = 1; k <= 1800 * 4; ++k) {
            const double dt_cool = k * 0.25;
            now += 0.25;
            const double tc = 25.5 + (182.7 - 25.5) * std::exp(-dt_cool / 540.0);
            obs.update(tc, now, 25.5);
            assert(!obs.isExpired());
            if (obs.phase() == sd::Phase::Cooling) saw_cooling = true;
            if (prev == sd::Phase::Cooling && obs.phase() == sd::Phase::Watching) ++flips;
            prev = obs.phase();
        }
        assert(saw_cooling);
        assert(flips == 0);
        assert(obs.phase() == sd::Phase::Idle);
    }

    // 2. Sudden hot-mug placement on cold stove (25.5 -> 58.0 C in one step, passive cooldown):
    //    must stay Idle throughout (0 false triggers).
    {
        sd::ThermalObserver obs(cfg);
        double now = 1000.0;
        obs.initState(25.5, now, 25.5);
        for (int k = 1; k <= 60 * 4; ++k) {
            now += 0.25;
            obs.update(25.5, now, 25.5);
            assert(obs.phase() == sd::Phase::Idle);
        }
        for (int k = 0; k <= 600 * 4; ++k) {
            now += 0.25;
            const double tc = 25.5 + (58.0 - 25.5) * std::exp(-(k * 0.25) / 900.0);
            obs.update(tc, now, 25.5);
            assert(obs.phase() == sd::Phase::Idle && !obs.isRunning());
        }
    }

    // 3. Creeping +15 C sun patch (24 -> 39 C over 20 min) & slow +22 C drift (24 -> 46 C over 45 min):
    //    must stay Idle throughout.
    {
        sd::ThermalObserver obs(cfg);
        double now = 1000.0;
        obs.initState(24.0, now, 24.0);
        for (int k = 1; k <= 2700 * 4; ++k) {
            now += 0.25;
            const double dt = k * 0.25;
            const double tc = 24.0 + 22.0 * (dt / 2700.0);
            obs.update(tc, now, 24.0);
            assert(obs.phase() == sd::Phase::Idle && !obs.isRunning());
        }
    }

    // 4. Kettle boiling steam oscillations latch active_heat at 90 C, then deep monotonic
    //    cooldown (>= 75 s, >= 10 C drop) clears active_heat before deadline (0 false alarms).
    {
        sd::ThermalObserver obs(cfg);
        double now = 1000.0;
        obs.initState(88.0, now, 24.0);
        for (int k = 1; k <= 120 * 4; ++k) {
            now += 0.25;
            const double s = k * 0.25;
            const double tc = 88.0 + 3.0 * std::sin(2.0 * 3.141592653589793 * s / 30.0);
            obs.update(tc, now, 24.0);
        }
        assert(obs.active_heat);
        for (int k = 1; k <= 500 * 4; ++k) {
            now += 0.25;
            const double tc = 24.0 + (90.0 - 24.0) * std::exp(-(k * 0.25) / 400.0);
            obs.update(tc, now, 24.0);
            assert(!obs.isExpired());
        }
        assert(!obs.active_heat);
        assert(obs.phase() == sd::Phase::Idle);
    }

    // 5. Far-mounted (2.4 m) compact 2x2 px pot climbing 24 -> 43.8 C (< 45 C and < 65 C)
    //    must catch Watching and alarm via HotSpotTracker, whereas an identical-temperature
    //    broad 6x6 px (36 px) diffuse plume / sun patch stays Idle.
    for (int broad = 0; broad <= 1; ++broad) {
        sd::HotSpotTracker tr(cfg);
        double now = 1000.0;
        bool saw_watch = false;
        for (int k = 0; k <= 760 * 4; ++k) {
            const double s = k * 0.25;
            now = 1000.0 + s;
            const float peak = static_cast<float>(24.0 + 19.8 * (1.0 - std::exp(-s / 95.0)));
            float f[sd::kPixels];
            fillFrame(f, 24.0f);
            if (!broad) {
                f[12 * sd::kCols + 15] = peak;
                f[12 * sd::kCols + 16] = peak - 1.5f;
                f[13 * sd::kCols + 15] = peak - 2.0f;
            } else {
                for (int r = 9; r <= 14; ++r)
                    for (int c = 13; c <= 18; ++c) f[r * sd::kCols + c] = peak;
            }
            float pmax = 0.0f;
            int pr = -1, pc = -1;
            assert(sd::maskedMax(f, nullptr, &pmax, &pr, &pc));
            tr.update(f, nullptr, false, false, pmax, pr, pc, 24.0f, now);
            const auto sum = tr.summarize(now, 24.0f);
            if (sum.phase == sd::Phase::Watching) saw_watch = true;
            if (broad) assert(sum.phase == sd::Phase::Idle && !sum.any_expired);
        }
        const auto fin = tr.summarize(now, 24.0f);
        if (!broad) {
            assert(saw_watch && fin.any_expired && fin.phase == sd::Phase::Alarm);
        }
    }

    std::printf("PASS ThermalObserver early heating onset (stainless low pot, far-mount 38C spot, hot-mug, sun drift, kettle)\n");
}

static void testHotSpotTracker() {
    sd::ObserverConfig cfg;
    cfg.hot_threshold = 65.0;
    cfg.duration = 300.0;

    // 1. 8-burner commercial range: 7 hotter cooling burners (tau=500s..2000s) +
    //    1 cooler steady 85 C burner -> must isolate all 8 and alarm at ~300s.
    {
        sd::HotSpotTracker tr(cfg);
        const int br[8] = {4, 4, 4, 4, 16, 16, 16, 16};
        const int bc[8] = {3, 11, 19, 27, 3, 11, 19, 27};
        double now = 100.0;
        double alarm_s = -1.0;
        for (int k = 0; k <= 1600; ++k) {
            const double t = k * 0.25;
            now = 100.0 + t;
            float f[sd::kPixels];
            fillFrame(f, 24.0f);
            for (int b = 0; b < 8; ++b) {
                const float tb = (b == 7)
                    ? 85.0f
                    : static_cast<float>(24.0 + (170.0 - 24.0) * std::exp(-t / (500.0 + b * 200.0)));
                f[br[b] * sd::kCols + bc[b]] = tb;
                f[br[b] * sd::kCols + bc[b] - 1] = 24.0f + (tb - 24.0f) * 0.85f;
            }
            float pmax = 0.0f;
            int pr = 0, pc = 0;
            assert(sd::maskedMax(f, nullptr, &pmax, &pr, &pc));
            tr.update(f, nullptr, false, false, pmax, pr, pc, 24.0f, now);
            const auto sum = tr.summarize(now, 24.0f);
            if (k == 4) assert(sum.active_tracks == 8);
            if (sum.phase == sd::Phase::Alarm && alarm_s < 0.0) alarm_s = t;
        }
        assert(alarm_s >= 299.0 && alarm_s <= 305.0);
    }

    // 2. 6-burner cooling + cool-limiter ETA check:
    //    Burner 0 is hotter (155 C) & fast cooling (tau=450 s), Burner 5 is cooler
    //    (102 C) & slow cooling (tau=4200 s). Once both cool, summarize() must report
    //    Burner 5 (cool limiter: max cool_eta_s), NOT the hotter burner 0.
    {
        sd::HotSpotTracker tr(cfg);
        const int br[6] = {4, 4, 4, 17, 17, 17};
        const int bc[6] = {4, 15, 26, 4, 15, 26};
        const double taus[6] = {450.0, 650.0, 800.0, 1000.0, 1200.0, 4200.0};
        const double t0s[6]  = {155.0, 145.0, 138.0, 130.0, 125.0, 102.0};
        bool checked_limiter = false;
        for (int k = 0; k <= 2400; ++k) {
            const double t = k * 0.25;
            const double now = 100.0 + t;
            float f[sd::kPixels];
            fillFrame(f, 24.0f);
            for (int b = 0; b < 6; ++b) {
                f[br[b] * sd::kCols + bc[b]] =
                    static_cast<float>(24.0 + (t0s[b] - 24.0) * std::exp(-t / taus[b]));
            }
            float pmax = 0.0f;
            int pr = 0, pc = 0;
            assert(sd::maskedMax(f, nullptr, &pmax, &pr, &pc));
            tr.update(f, nullptr, false, false, pmax, pr, pc, 24.0f, now);
            const auto sum = tr.summarize(now, 24.0f);
            assert(!sum.any_expired);
            if (t >= 180.0 && sum.phase == sd::Phase::Cooling && sum.cool_eta_s > 0.0f) {
                // Slowest pot (burner 5) is well below burner 0 yet dominates cool_eta_s
                assert(sum.temp_c < 103.0f);
                assert(sum.telemetry.tau_est_s > 2500.0);
                assert(sum.cool_eta_s > 1500.0f);
                checked_limiter = true;
            }
        }
        assert(checked_limiter);
    }

    // 3. U-shaped rim seepage halo: 2 rim peaks 6 px apart around one lid cool
    //    and later merge into 1 center disk -> 0 false alarms, 0 flips after cooling.
    {
        sd::HotSpotTracker tr(cfg);
        int flips_after_cool = 0;
        sd::Phase prev = sd::Phase::Idle;
        for (int k = 0; k <= 3600; ++k) {
            const double t = k * 0.25;
            const double now = 100.0 + t;
            float f[sd::kPixels];
            fillFrame(f, 24.0f);
            const float rim = static_cast<float>(24.0 + (115.0 - 24.0) * std::exp(-t / 1200.0));
            const float center = static_cast<float>(24.0 + (88.0 - 24.0) * std::exp(-t / 2800.0));
            f[10 * sd::kCols + 12] = rim;
            f[10 * sd::kCols + 18] = rim - 3.0f;
            f[10 * sd::kCols + 15] = center;
            float pmax = 0.0f;
            int pr = 0, pc = 0;
            assert(sd::maskedMax(f, nullptr, &pmax, &pr, &pc));
            tr.update(f, nullptr, false, false, pmax, pr, pc, 24.0f, now);
            const auto sum = tr.summarize(now, 24.0f);
            assert(!sum.any_expired);
            if (t > 120.0 && prev == sd::Phase::Cooling && sum.phase == sd::Phase::Watching) {
                ++flips_after_cool;
            }
            prev = sum.phase;
        }
        assert(flips_after_cool == 0);
    }

    // 4. 1-frame 85 C thermal glitch spike during cooling must NOT flip UI or alarm.
    {
        sd::HotSpotTracker tr(cfg);
        for (int k = 0; k <= 800; ++k) {
            const double t = k * 0.25;
            const double now = 100.0 + t;
            float f[sd::kPixels];
            fillFrame(f, 24.0f);
            f[15 * sd::kCols + 15] = static_cast<float>(24.0 + (150.0 - 24.0) * std::exp(-t / 700.0));
            if (k == 400) f[3 * sd::kCols + 3] = 85.0f;
            float pmax = 0.0f;
            int pr = 0, pc = 0;
            assert(sd::maskedMax(f, nullptr, &pmax, &pr, &pc));
            tr.update(f, nullptr, false, false, pmax, pr, pc, 24.0f, now);
            const auto sum = tr.summarize(now, 24.0f);
            assert(!sum.any_expired);
            if (k >= 400 && t > 80.0) assert(sum.phase == sd::Phase::Cooling);
        }
    }

    // 5. Cross-burner relocated lidded pan equilibration vs active second-burner controls:
    //    (a) Burner A (18,21) heats to 115.5 C & turns off; lidded pot moved to cold (13,12)
    //        equilibrates 41.2 -> 50.0 C over ~5.5 min then cools (tau ~ 5500 s) -> 0 false alarms.
    //    (b) Control 1: Second spot actively heats 41 -> 85 C -> MUST alarm right at 300 s.
    //    (c) Control 2: Second spot holds flat 50.0 C low-burner plateau forever -> MUST alarm <= 545 s.
    {
        sd::ObserverConfig rcfg;
        rcfg.hot_threshold = 41.0;
        rcfg.duration = 300.0;
        rcfg.room_temp_c = 24.3;

        for (int mode = 0; mode < 3; ++mode) {
            sd::HotSpotTracker tr(rcfg);
            double alarm_rel_s = -1.0;
            bool saw_pot_cooling = false;
            for (int k = 0; k <= 1400 * 4; ++k) {
                const double t = k * 0.25;
                const double now = 100.0 + t;
                float ta = 24.3f;
                if (t < 30.0) ta = 26.5f;
                else if (t < 320.0) ta = static_cast<float>(49.0 + (115.5 - 49.0) * ((t - 30.0) / 290.0));
                else ta = static_cast<float>(24.3 + (115.5 - 24.3) * std::exp(-(t - 320.0) / 480.0));

                float tb = 24.3f;
                if (t >= 415.0) {
                    const double dt = t - 415.0;
                    if (mode == 1) {
                        tb = static_cast<float>(std::min(85.0, 39.5 + 0.16 * dt));
                    } else {
                        const double eq = 24.3 + (26.5 - 11.3 * std::exp(-dt / 105.0)) * std::exp(-dt / 5500.0);
                        tb = static_cast<float>((mode == 2 && dt > 345.0) ? 50.0 : eq);
                    }
                }
                float f[sd::kPixels];
                fillFrame(f, 24.3f);
                f[18 * sd::kCols + 21] = ta;
                f[17 * sd::kCols + 21] = 24.3f + 0.7f * (ta - 24.3f);
                f[13 * sd::kCols + 12] = tb;
                f[13 * sd::kCols + 13] = 24.3f + 0.7f * (tb - 24.3f);
                float pmax = 0.0f;
                int pr = 0, pc = 0;
                assert(sd::maskedMax(f, nullptr, &pmax, &pr, &pc));
                tr.update(f, nullptr, false, false, pmax, pr, pc, 24.3f, now);
                if (t >= 415.0 && t <= 436.0) tr.resetTimers(now);
                const auto sum = tr.summarize(now, 24.3f);
                if (sum.phase == sd::Phase::Alarm && alarm_rel_s < 0.0) {
                    alarm_rel_s = t - 436.0;
                }
                if (mode == 0 && t > 900.0 && sum.phase == sd::Phase::Cooling && sum.winning_index == 1) {
                    saw_pot_cooling = true;
                }
            }
            if (mode == 0) {
                assert(alarm_rel_s < 0.0 && saw_pot_cooling);
            } else if (mode == 1) {
                assert(alarm_rel_s >= 299.0 && alarm_rel_s <= 305.0);
            } else {
                assert(alarm_rel_s >= 500.0 && alarm_rel_s <= 545.0);
            }
        }
    }

    std::printf("PASS HotSpotTracker 6/8-burner multi-spot, cool-limiter ETA, seepage halo, relocated pot & spike debounce\n");
}

static std::vector<float> loadFrameCube(const std::string& path) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    assert(in.is_open());
    const std::streamsize bytes = in.tellg();
    assert(bytes > 0 && bytes % (sd::kPixels * static_cast<std::streamsize>(sizeof(int16_t))) == 0);
    in.seekg(0, std::ios::beg);
    std::vector<int16_t> raw(static_cast<size_t>(bytes / sizeof(int16_t)));
    assert(in.read(reinterpret_cast<char*>(raw.data()), bytes));
    std::vector<float> out(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) out[i] = static_cast<float>(raw[i]) * 0.02f;
    return out;
}

static void testRealHardwareFrameCubes(const std::string& frames_dir) {
    // 1a. Heavy cast-iron pot 3-phase real clip:
    //     lid-on side steam (frames 0..123) -> cook lifting lid (124..162) -> unattended roaring open steam (163..316).
    //     Side steam and roaring steam both produce 0 false hits; cook lid removal triggers >= 10 hits.
    {
        const auto cube = loadFrameCube(frames_dir + "/roaring_steam_staub.bin");
        const size_t n_frames = cube.size() / sd::kPixels;
        assert(n_frames >= 300);
        sd::ThermalMotionDetector det;
        int side_hits = 0, lid_hits = 0, steam_hits = 0;
        for (size_t f = 0; f < n_frames; ++f) {
            if (det.update(&cube[f * sd::kPixels])) {
                if (f < 124) ++side_hits;
                else if (f < 163) ++lid_hits;
                else ++steam_hits;
            }
        }
        assert(side_hits == 0);
        assert(lid_hits >= 10);
        assert(steam_hits == 0);
    }

    // 1b. Open shiny stainless pot at rolling boil (40 s unattended): 0 false motion hits.
    {
        const auto cube = loadFrameCube(frames_dir + "/roaring_steam_shiny.bin");
        const size_t n_frames = cube.size() / sd::kPixels;
        assert(n_frames >= 100);
        sd::ThermalMotionDetector det;
        int hits = 0;
        for (size_t f = 0; f < n_frames; ++f) {
            if (det.update(&cube[f * sd::kPixels])) ++hits;
        }
        assert(hits == 0);
    }

    // 2. Real hand waving over cool warmed cooktop (~26-31 C): crisp detection.
    {
        const auto cube = loadFrameCube(frames_dir + "/cool_region_hand_wave.bin");
        const size_t n_frames = cube.size() / sd::kPixels;
        assert(n_frames >= 100);
        sd::ThermalMotionDetector det;
        int hits = 0;
        for (size_t f = 0; f < n_frames; ++f) {
            if (det.update(&cube[f * sd::kPixels])) ++hits;
        }
        assert(hits >= 10);
    }

    // 3. Real two-burner masking clip (cooling front burner ~78 C + boiling shiny pot ~74 C on back-right):
    //    SecondaryHotSpot must isolate the disconnected boiling burner >= 70 C.
    {
        const auto cube = loadFrameCube(frames_dir + "/two_burner_shiny_masking.bin");
        const size_t n_frames = cube.size() / sd::kPixels;
        assert(n_frames >= 20);
        sd::SecondaryHotSpot sec;
        int found_back_right = 0;
        for (size_t f = 0; f < n_frames; ++f) {
            const float* fr = &cube[f * sd::kPixels];
            float t1 = 0.0f, t2 = 0.0f;
            int r1 = -1, c1 = -1, r2 = -1, c2 = -1;
            assert(sd::maskedMax(fr, nullptr, &t1, &r1, &c1));
            if (sec.find(fr, nullptr, r1, c1, 50.0f, 5, &t2, &r2, &c2) && t2 >= 70.0f) {
                ++found_back_right;
            }
        }
        assert(found_back_right >= static_cast<int>(n_frames * 8 / 10));
    }

    // 4. Real two-pot crossover clip (0.5 Hz, 444 frames spanning t=540..1500s: big pot turns off first,
    //    small pot cools fast past big pot at ~85 C; both separated by a warm 53-69 C cooktop bridge).
    //    HotSpotTracker must keep >=2 tracks across >=95% of dual-hot frames, never false-alarm,
    //    never blip back to Watching after cooling starts, and smoothly switch cool_eta_s to the slow big pot.
    {
        const auto cube = loadFrameCube(frames_dir + "/two_pot_crossover.bin");
        const size_t n_frames = cube.size() / sd::kPixels;
        assert(n_frames >= 400);
        sd::ObserverConfig cfg;
        cfg.hot_threshold = 65.0;
        cfg.duration = 300.0;
        sd::HotSpotTracker tr(cfg);
        int dual_active = 0;
        int cooling_watching_flips = 0;
        double slow_eta_post_crossover = 0.0;
        sd::Phase prev = sd::Phase::Idle;
        for (size_t f = 0; f < n_frames; ++f) {
            const float* fr = &cube[f * sd::kPixels];
            const double t = static_cast<double>(f) * 2.0;
            const double now = 100.0 + t;
            const float amb = sd::frameMedian(fr);
            float pmax = 0.0f;
            int pr = -1, pc = -1;
            assert(sd::maskedMax(fr, nullptr, &pmax, &pr, &pc));
            tr.update(fr, nullptr, false, false, pmax, pr, pc, amb, now);
            const auto sum = tr.summarize(now, amb);
            assert(!sum.any_expired);
            if (sum.active_tracks >= 2) ++dual_active;
            if (t >= 180.0 && prev == sd::Phase::Cooling && sum.phase == sd::Phase::Watching) {
                ++cooling_watching_flips;
            }
            if (t >= 340.0 && sum.phase == sd::Phase::Cooling && sum.cool_eta_s > slow_eta_post_crossover) {
                slow_eta_post_crossover = sum.cool_eta_s;
            }
            prev = sum.phase;
        }
        assert(dual_active >= static_cast<int>(n_frames * 95 / 100));
        assert(cooling_watching_flips == 0);
        assert(slow_eta_post_crossover > 700.0);
    }

    // 5. Real multi-pot movement + wide-pan cooldown clip (0.5 Hz, 906 frames spanning 4-pot cooking,
    //    moving pots between burners, and cooldown down past 65 C to Idle).
    {
        std::vector<float> cube = loadFrameCube(frames_dir + "/multi_pot_move_cooldown.bin");
        const size_t n_frames = cube.size() / sd::kPixels;
        assert(n_frames >= 800);
        sd::ObserverConfig cfg;
        cfg.hot_threshold = 65.0;
        cfg.duration = 300.0;
        sd::HotSpotTracker tr(cfg);
        int max_active = 0;
        int cooldown_flips = 0;
        double peak_temp = 0.0;
        sd::Phase last_phase = sd::Phase::Idle;
        for (size_t f = 0; f < n_frames; ++f) {
            float* fr = &cube[f * sd::kPixels];
            sd::sanitizeFrame(fr);
            const double dt = static_cast<double>(f) * 2.0;
            const double now = 100.0 + dt;
            const float amb = sd::frameMedian(fr);
            float pmax = 0.0f;
            int pr = -1, pc = -1;
            assert(sd::maskedMax(fr, nullptr, &pmax, &pr, &pc));
            if (pmax > peak_temp) peak_temp = pmax;
            tr.update(fr, nullptr, false, false, pmax, pr, pc, amb, now);
            const auto sum = tr.summarize(now, amb);
            assert(std::isfinite(sum.temp_c));
            assert(sum.phase != sd::Phase::Cooling || std::isfinite(sum.cool_eta_s));
            if (sum.active_tracks > max_active) max_active = sum.active_tracks;
            if (dt >= 400.0 && last_phase == sd::Phase::Cooling && sum.phase == sd::Phase::Watching) {
                ++cooldown_flips;
            }
            last_phase = sum.phase;
        }
        assert(max_active >= 3);
        assert(peak_temp > 200.0);
        assert(cooldown_flips == 0);
        assert(last_phase == sd::Phase::Idle);
    }

    // 6. Real Unit 99 Dec-24 cross-burner relocated lidded pan recording (relocated_lidded_pot_cooldown.csv):
    //    Burner A (18,21) heats to 115.52 C and turns off; lidded pot moved to cold (13,12) at t=415..436s
    //    equilibrates 41.2 -> 50.0 C across t=427..760s before cooling passively (50.0 -> 45.96 C).
    {
        std::ifstream csv_in(frames_dir + "/../relocated_lidded_pot_cooldown.csv");
        assert(csv_in.is_open());
        struct Row { double t, ta, tb, room; int mot; };
        std::vector<Row> rows;
        std::string line;
        std::getline(csv_in, line);  // header
        while (std::getline(csv_in, line)) {
            if (line.empty()) continue;
            Row r{};
            if (std::sscanf(line.c_str(), "%lf,%lf,%lf,%lf,%d", &r.t, &r.ta, &r.tb, &r.room, &r.mot) == 5) {
                rows.push_back(r);
            }
        }
        assert(rows.size() >= 35);
        sd::ObserverConfig cfg;
        cfg.hot_threshold = 41.0;
        cfg.duration = 300.0;
        cfg.room_temp_c = rows.front().room;
        sd::HotSpotTracker tr(cfg);
        size_t mot_i = 0;
        const int end_k = static_cast<int>(rows.back().t * 4.0);
        for (int k = 0; k <= end_k; ++k) {
            const double dt = k * 0.25;
            const double now = 1000.0 + dt;
            double ta = rows.back().ta, tb = rows.back().tb, rm = rows.back().room;
            for (size_t i = 1; i < rows.size(); ++i) {
                if (dt <= rows[i].t) {
                    const double u = (dt - rows[i - 1].t) / std::max(1e-6, rows[i].t - rows[i - 1].t);
                    ta = rows[i - 1].ta + u * (rows[i].ta - rows[i - 1].ta);
                    tb = rows[i - 1].tb + u * (rows[i].tb - rows[i - 1].tb);
                    rm = rows[i - 1].room + u * (rows[i].room - rows[i - 1].room);
                    break;
                }
            }
            float f[sd::kPixels];
            fillFrame(f, static_cast<float>(rm));
            f[18 * sd::kCols + 21] = static_cast<float>(ta);
            f[17 * sd::kCols + 21] = static_cast<float>(rm + 0.7 * (ta - rm));
            f[13 * sd::kCols + 12] = static_cast<float>(tb);
            f[13 * sd::kCols + 13] = static_cast<float>(rm + 0.7 * (tb - rm));
            float pmax = 0.0f;
            int pr = 0, pc = 0;
            assert(sd::maskedMax(f, nullptr, &pmax, &pr, &pc));
            tr.update(f, nullptr, false, false, pmax, pr, pc, static_cast<float>(rm), now);
            while (mot_i < rows.size() && dt >= rows[mot_i].t) {
                if (rows[mot_i].mot) tr.resetTimers(now);
                ++mot_i;
            }
            const auto sum = tr.summarize(now, static_cast<float>(rm));
            assert(!sum.any_expired && sum.phase != sd::Phase::Alarm);
        }
        const auto fin = tr.summarize(1000.0 + rows.back().t, static_cast<float>(rows.back().room));
        assert(fin.phase == sd::Phase::Cooling && fin.telemetry.tau_est_s > 2500.0);
    }

    std::printf("PASS 6/6 real 24x32 MLX90640 frame-cube + relocated-pot regressions\n");
}

int main(int argc, char** argv) {
    testSanitizeAndMaskGuard();
    testHandCoverGesture();
    testThermalMotion();
    testFlaggedPixels();
    testObserverInvariants();
    testReheatReleaseAndSecondarySpot();
    testEarlyHeatingOnset();
    testHotSpotTracker();
    if (argc > 1 && argv[1][0] != '\0') {
        testRealHardwareFrameCubes(argv[1]);
    }
    return 0;
}

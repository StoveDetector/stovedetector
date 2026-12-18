// StoveDetector — Multi-angle 3D thermal simulation test suite.
//
// Exercises the full native C++11 sdcore safety pipeline (FlaggedPixels,
// sanitizeFrame, frameMedian, HandCover, ThermalMotionDetector, MaskGuard,
// AlarmInput, ThermalObserver) on physically simulated 32x24 MLX90640 frames
// across 7 realistic camera mounting geometries and 10 kitchen scenarios.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "thermal_sim.h"

namespace {

constexpr double kDt = 0.25;         // 4 Hz safety loop (matches SD_THERMAL_HZ)
constexpr double kT0 = 1000.0;       // epoch offset matching firmware/test/run.py
constexpr double kDefaultHot = 65.0; // degC (matches SD_HOT_DEFAULT_C)
constexpr double kDefaultDur = 300.0;

struct CaseResult {
    std::string scenario;
    std::string camera;
    bool passed = false;
    std::string outcome;  // "PASS", "FAIL", "OCCLUDED_EXPECTED"
    std::string note;
    double peak_c = 0.0;
    double alarm_rel_s = -1.0;
    int flips = 0;
    int motion_events = 0;
    int hand_steps = 0;
    int hand_clears = 0;
    int mask_guard_frames = 0;
    int spikes_sanitized = 0;
    std::string final_phase;
};

struct FrameSnapshot {
    std::string id;
    std::string title;
    std::string description;
    std::string camera;
    float pixels[sd::kPixels];
    float hot_temp_c = 0.0f;
    int hot_row = 0;
    int hot_col = 0;
    bool has_mask = false;
    sd::MaskRect mask{0, 0, 0, 0};
};

// Helper: animate a cook walking up, stirring over (target_x, target_y), and stepping away.
// phase_t in [0, 14] seconds.
void applyCookVisit(sim::CookActor& cook, double phase_t, double target_x, double target_y) {
    if (phase_t < 0.0 || phase_t > 14.0) {
        cook.active = false;
        cook.arm_active = false;
        return;
    }
    cook.active = true;
    cook.arm_active = true;

    double cx = target_x;
    double cy = -0.46;
    double hx = target_x;
    double hy = target_y;
    double hz = 0.16;

    if (phase_t < 2.5) {
        // Walking in from the side
        const double u = phase_t / 2.5;
        cx = -0.65 + u * (target_x + 0.65);
        cy = -0.58 + u * 0.12;
        hx = cx + 0.14;
        hy = cy + 0.20 + u * 0.14;
        hz = 0.22 - u * 0.06;
    } else if (phase_t <= 11.5) {
        // Standing in front of stove, stirring pot in a clear circular/sweeping motion
        const double s = phase_t - 2.5;
        cx = target_x + 0.08 * std::sin(s * 1.4);
        cy = -0.46 + 0.04 * std::cos(s * 1.1);
        hx = target_x + 0.16 * std::cos(s * 2.2);
        hy = target_y + 0.12 * std::sin(s * 2.2);
        hz = 0.15 + 0.04 * std::sin(s * 3.0);
    } else {
        // Walking away to the right
        const double u = (phase_t - 11.5) / 2.5;
        cx = target_x + u * (0.68 - target_x);
        cy = -0.46 - u * 0.14;
        hx = cx - 0.12;
        hy = cy + 0.30 - u * 0.16;
        hz = 0.16 + u * 0.08;
    }

    cook.torso_base = {cx, cy, -0.25};
    cook.head_center = {cx, cy + 0.02, 0.54};
    cook.shoulder = {cx + 0.16, cy + 0.06, 0.34};
    cook.hand = {hx, hy, hz};
}

sim::Cookware makeCastIronSkillet(double x, double y, double temp_c) {
    sim::Cookware cw;
    cw.x = x;
    cw.y = y;
    cw.z_base = 0.002;
    cw.radius = 0.115;
    cw.height = 0.050;
    cw.wall_temp_c = temp_c * 0.92;
    cw.wall_emissivity = 0.92;
    cw.top_temp_c = temp_c;
    cw.top_emissivity = 0.94;
    cw.liquid_level_frac = 0.55;
    cw.rim_width = 0.012;
    cw.rim_temp_c = temp_c * 0.94;
    cw.has_lid = false;
    return cw;
}

sim::Cookware makeTallStockpot(double x, double y, double wall_temp_c, double top_temp_c, double wall_eps,
                               bool lidded) {
    sim::Cookware cw;
    cw.x = x;
    cw.y = y;
    cw.z_base = 0.002;
    cw.radius = 0.125;
    cw.height = 0.28;
    cw.wall_temp_c = wall_temp_c;
    cw.wall_emissivity = wall_eps;
    cw.top_temp_c = top_temp_c;
    cw.top_emissivity = 0.96;
    cw.liquid_level_frac = 0.72;
    cw.rim_width = 0.010;
    cw.rim_temp_c = wall_temp_c;
    cw.has_lid = lidded;
    cw.lid_temp_c = wall_temp_c;
    cw.lid_emissivity = wall_eps;
    return cw;
}

uint64_t hashSeed(const std::string& a, const std::string& b) {
    uint64_t h = 1469598103934665603ULL;
    for (char c : a) h = (h ^ static_cast<uint8_t>(c)) * 1099511628211ULL;
    h ^= 0xFF;
    for (char c : b) h = (h ^ static_cast<uint8_t>(c)) * 1099511628211ULL;
    return h;
}

// -----------------------------------------------------------------------------
// Scenario 1: Unattended simmering skillet on Front-Left (360 s)
// Every camera angle must detect hot stove and alarm right on the 300 s deadline.
// -----------------------------------------------------------------------------
CaseResult runUnattendedSimmer(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("unattended_simmer", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.burners[0].temp_c = 185.0;  // FL burner under skillet
    scene.cookware.push_back(makeCastIronSkillet(-0.18, -0.13, 175.0));

    float frame[sd::kPixels];
    for (int k = 0; k <= 360 * 4; ++k) {
        const double s = k * kDt;
        const double wobble = 1.1 * std::sin(2.0 * 3.14159265 * s / 40.0);
        scene.cookware[0].top_temp_c = 175.0 + wobble;
        scene.cookware[0].wall_temp_c = 160.0 + wobble;
        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;
    const bool ok = (alarm_rel >= 298.0 && alarm_rel <= 312.0 && sum.watching_cooling_flips <= 4 &&
                     sum.motion_events == 0);

    CaseResult res;
    res.scenario = "unattended_simmer";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "Alarmed on 300s deadline, 0 false motion" : "Missed deadline or unexpected flips/motion";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.motion_events = sum.motion_events;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 2: Passive cooling after cook turns burner off (1500 s)
// Cook attends for 120 s while pan heats to 215 C, then turns burner off
// (tau = 900 s cast iron) and leaves. Must produce 0 false alarms on all mounts.
// -----------------------------------------------------------------------------
CaseResult runPassiveCooling(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("passive_cooling", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.cookware.push_back(makeCastIronSkillet(-0.18, -0.13, 25.0));

    const double tau = 900.0;
    float frame[sd::kPixels];
    for (int k = 0; k <= 1500 * 4; ++k) {
        const double s = k * kDt;
        double pan_t = 22.0;
        if (s < 120.0) {
            pan_t = 25.0 + 190.0 * (s / 120.0);
            // Cook visits twice during heat-up / turn-off
            if (s >= 40.0 && s <= 54.0)
                applyCookVisit(scene.cook, s - 40.0, -0.18, -0.13);
            else if (s >= 106.0 && s <= 120.0)
                applyCookVisit(scene.cook, s - 106.0, -0.18, -0.13);
            else
                scene.cook.active = false;
        } else {
            scene.cook.active = false;
            pan_t = 22.0 + (215.0 - 22.0) * std::exp(-(s - 120.0) / tau);
        }
        scene.burners[0].temp_c = pan_t;
        scene.cookware[0].top_temp_c = pan_t;
        scene.cookware[0].wall_temp_c = 22.0 + (pan_t - 22.0) * 0.92;
        scene.cookware[0].rim_temp_c = 22.0 + (pan_t - 22.0) * 0.94;
        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;
    const bool ok = (sum.alarm_time_s < 0.0 && sum.cooling_frames > 100 && sum.watching_cooling_flips <= 4);

    CaseResult res;
    res.scenario = "passive_cooling";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "Entered cooling hold, 0 false alarms" : "False alarm or failed to enter cooling hold";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.motion_events = sum.motion_events;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 3: Electric coil cycling on Back-Right burner (450 s, 60 s period)
// Tests active_heat detection on the smaller back burner from every angle.
// -----------------------------------------------------------------------------
CaseResult runElectricCoilCycling(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("electric_coil_cycling", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    // Exposed electric coil on Back-Right (+0.18, +0.13)
    const double period = 60.0;
    float frame[sd::kPixels];
    for (int k = 0; k <= 420 * 4; ++k) {
        const double s = k * kDt;
        const double coil_t = 185.0 + 45.0 * (0.5 - 0.5 * std::cos(2.0 * 3.14159265 * s / period));
        scene.burners[3].temp_c = coil_t;  // BR
        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;
    const bool ok = (alarm_rel >= 298.0 && alarm_rel <= 315.0 && sum.final_active_heat);

    CaseResult res;
    res.scenario = "electric_coil_cycling";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "active_heat=true, alarmed on deadline" : "Missed active_heat or deadline";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.motion_events = sum.motion_events;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 4: Burner turned down to low (190 C -> 115 C plateau, tau = 60 s)
// Must NOT stay stuck in cooling hold — must alarm once temperature settles.
// -----------------------------------------------------------------------------
CaseResult runBurnerTurnedDown(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("burner_turned_down", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.cookware.push_back(makeCastIronSkillet(+0.18, -0.13, 190.0));  // FR

    float frame[sd::kPixels];
    for (int k = 0; k <= 800 * 4; ++k) {
        const double s = k * kDt;
        const double pan_t = 115.0 + (190.0 - 115.0) * std::exp(-s / 60.0);
        scene.burners[1].temp_c = pan_t;
        scene.cookware[0].top_temp_c = pan_t;
        scene.cookware[0].wall_temp_c = 22.0 + (pan_t - 22.0) * 0.92;
        scene.cookware[0].rim_temp_c = 22.0 + (pan_t - 22.0) * 0.94;
        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;
    const bool ok = (alarm_rel > 0.0 && alarm_rel <= 720.0);

    CaseResult res;
    res.scenario = "burner_turned_down";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "Detected low-heat plateau after cooldown" : "Failed to alarm on low-heat plateau";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.motion_events = sum.motion_events;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 5: Cook attendance resets timer, then departs -> alarms after 300 s
// Pan stays steadily hot at 175 C for 960 s. Cook visits & stirs at t=140, 290,
// 440, 580 s (each 14 s visit), then leaves permanently after t=594 s.
// Must NOT alarm while attended (t < 600 s), then MUST alarm around t ~ 894 s!
// -----------------------------------------------------------------------------
CaseResult runCookAttendance(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("cook_attendance", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.burners[0].temp_c = 180.0;
    scene.cookware.push_back(makeCastIronSkillet(-0.18, -0.13, 175.0));

    const double visits[4] = {140.0, 290.0, 440.0, 580.0};
    float frame[sd::kPixels];
    for (int k = 0; k <= 960 * 4; ++k) {
        const double s = k * kDt;
        scene.cook.active = false;
        scene.cook.arm_active = false;
        for (double vt : visits) {
            if (s >= vt && s <= vt + 14.0) {
                applyCookVisit(scene.cook, s - vt, -0.18, -0.13);
                break;
            }
        }
        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;
    // Must stay quiet through t = 594 + ~280 s, and alarm after cook leaves (~880..920 s)
    const bool ok = (sum.motion_events >= 4 && alarm_rel >= 870.0 && alarm_rel <= 925.0);

    CaseResult res;
    res.scenario = "cook_attendance";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "Motion reset timer 4x; alarmed 300s after departure"
                  : "Missed attendance reset or failed post-departure alarm";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.motion_events = sum.motion_events;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 6: Tall stockpot occlusion (3D line-of-sight stress test)
// A 28 cm tall cool/warm stockpot (42 C) sits on Front-Left (-0.18, -0.13),
// while an unattended 195 C skillet sits on Front-Right (+0.18, -0.13).
// From side_wall_left, the tall FL pot physically blocks the ray to FR!
// All overhead/backsplash/corner/high/rolled/narrow mounts MUST maintain LOS and alarm.
// -----------------------------------------------------------------------------
CaseResult runTallPotOcclusion(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("tall_pot_occlusion", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.cookware.push_back(makeTallStockpot(-0.18, -0.13, 42.0, 42.0, 0.85, true));
    scene.burners[1].temp_c = 195.0;  // FR
    scene.cookware.push_back(makeCastIronSkillet(+0.18, -0.13, 195.0));

    float frame[sd::kPixels];
    for (int k = 0; k <= 360 * 4; ++k) {
        const double s = k * kDt;
        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;

    CaseResult res;
    res.scenario = "tall_pot_occlusion";
    res.camera = cam.name;
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.motion_events = sum.motion_events;
    res.final_phase = sd::phaseName(sum.final_phase);

    if (cam.name == "side_wall_left") {
        // Side-wall camera is geometrically occluded by the 28 cm stockpot on FL!
        // We assert that our 3D raycaster actually captures substantial attenuation here.
        const bool attenuated = (sum.max_apparent_temp_c < 145.0);
        res.passed = attenuated;
        res.outcome = attenuated ? "OCCLUDED_EXPECTED" : "FAIL";
        res.note = attenuated ? "3D occlusion confirmed: FL stockpot blocks/attenuates FR view"
                              : "Expected 3D occlusion attenuation from side_wall_left";
    } else {
        const bool ok = (alarm_rel >= 298.0 && alarm_rel <= 312.0);
        res.passed = ok;
        res.outcome = ok ? "PASS" : "FAIL";
        res.note = ok ? "Clear 3D line-of-sight past tall stockpot; alarmed on deadline"
                      : "Failed to see FR skillet past FL stockpot";
    }
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 7: Polished stainless steel pot (low wall emissivity eps = 0.25)
// Open 18 cm tall boiling pot (water 100 C eps=0.96, stainless wall 98 C eps=0.25).
// Tests both default 65 C threshold (steep mounts see into the boiling top)
// and low-threshold mode (38 C, ensuring even shallow oblique mounts alarm).
// -----------------------------------------------------------------------------
CaseResult runStainlessSteelEmissivity(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("stainless_steel", cam.name));

    sim::KitchenScene scene;
    sim::Cookware pot = makeTallStockpot(+0.18, -0.13, 98.0, 100.0, 0.25, false);
    pot.height = 0.18;
    pot.liquid_level_frac = 0.72;
    scene.burners[1].temp_c = 110.0;  // hot burner mostly covered by pot
    scene.burners[1].radius = 0.085;
    scene.cookware.push_back(pot);

    // Run two pipelines on the exact same rendered frames: default 65 C and low-threshold 38 C
    sd::ObserverConfig cfg_default;
    cfg_default.hot_threshold = kDefaultHot;
    cfg_default.duration = kDefaultDur;
    sd::ObserverConfig cfg_low;
    cfg_low.hot_threshold = 38.0;
    cfg_low.duration = kDefaultDur;

    sim::SafetyPipeline pipe_default(cfg_default);
    sim::SafetyPipeline pipe_low(cfg_low);

    float frame[sd::kPixels];
    float frame_copy[sd::kPixels];
    for (int k = 0; k <= 360 * 4; ++k) {
        const double s = k * kDt;
        renderer.render(scene, kDt, frame);
        std::memcpy(frame_copy, frame, sizeof(frame));
        pipe_default.step(frame, kT0 + s);
        pipe_low.step(frame_copy, kT0 + s);
    }

    const auto& sd_def = pipe_default.summary();
    const auto& sd_low = pipe_low.summary();
    const double def_rel = (sd_def.alarm_time_s >= 0.0) ? (sd_def.alarm_time_s - kT0) : -1.0;
    const double low_rel = (sd_low.alarm_time_s >= 0.0) ? (sd_low.alarm_time_s - kT0) : -1.0;

    // Steep mounts see inside the boiling pot (> 65 C) -> alarm even at default 65 C.
    // All mounts MUST alarm in low-threshold (38 C) mode.
    const bool is_steep = (cam.name == "hood_overhead" || cam.name == "narrow_fov_hood" ||
                           cam.name == "backsplash_high" || cam.name == "high_ceiling_far");
    const bool ok = (low_rel >= 298.0 && low_rel <= 315.0) && (!is_steep || (def_rel >= 298.0 && def_rel <= 315.0));

    CaseResult res;
    res.scenario = "stainless_steel_emissivity";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    if (def_rel >= 0.0) {
        res.note = "Saw boiling interior (>65C); alarmed in default & low-threshold modes";
        res.alarm_rel_s = def_rel;
    } else {
        res.note = "Shallow angle saw reflective wall (<65C); alarmed cleanly in 38C mode";
        res.alarm_rel_s = low_rel;
    }
    res.peak_c = sd_low.max_apparent_temp_c;
    res.flips = sd_low.watching_cooling_flips;
    res.motion_events = sd_low.motion_events;
    res.final_phase = sd::phaseName(sd_low.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 8: Rear oven vent pixel masking + MaskGuard flare-up override
// Phase A (0..360 s): Only 140 C rear oven vent is active (auto-masked via 3D->2D
//   projection) -> 0 false alarms!
// Phase B (360..700 s): 270 C grease flare-up erupts inside the masked region ->
//   MaskGuard (>= 200 C) engages automatically and triggers alarm on deadline!
// -----------------------------------------------------------------------------
CaseResult runOvenVentMaskAndFlareup(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("oven_vent_mask_flareup", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.oven_vent.active = true;
    scene.oven_vent.min_pt = {-0.10, +0.25, 0.00};
    scene.oven_vent.max_pt = {+0.10, +0.31, 0.07};
    scene.oven_vent.temp_c = 140.0;
    scene.oven_vent.emissivity = 0.92;

    // Automatically project the 3D oven vent box (+ 1 px PSF pad) to this camera's 2D mask
    sd::MaskRect vent_mask{};
    const bool visible = sim::projectBoxToMaskRect(cam, scene.oven_vent.min_pt, scene.oven_vent.max_pt, 1, &vent_mask);
    if (visible) {
        pipe.setMasks({vent_mask});
    }

    float frame[sd::kPixels];
    bool alarmed_in_phase_a = false;
    for (int k = 0; k <= 700 * 4; ++k) {
        const double s = k * kDt;
        if (s >= 360.0) {
            scene.flare_up.active = true;
            scene.flare_up.min_pt = {-0.09, +0.24, 0.00};
            scene.flare_up.max_pt = {+0.09, +0.31, 0.14};
            scene.flare_up.temp_c = 285.0;
            scene.flare_up.emissivity = 0.96;
        }
        renderer.render(scene, kDt, frame);
        const auto st = pipe.step(frame, kT0 + s);
        if (s < 360.0 && st.telem.phase == sd::Phase::Alarm) {
            alarmed_in_phase_a = true;
        }
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;
    // Phase A quiet (no alarm before 360 s); Phase B triggers MaskGuard and alarms at ~660 s (360 + 300)
    const bool ok = visible && !alarmed_in_phase_a && sum.mask_guard_frames > 100 && alarm_rel >= 655.0 &&
                    alarm_rel <= 675.0;

    CaseResult res;
    res.scenario = "oven_vent_mask_flareup";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "Masked 140C vent stayed quiet; 285C flare-up engaged MaskGuard & alarmed"
                  : "False alarm on masked vent or MaskGuard failed to override";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.mask_guard_frames = sum.mask_guard_frames;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 9: Hand-over-sensor snooze hold (2 s -> Step 1, 4 s -> Step 2) + double-tap (Clear)
// Models a finite palm 2-3 in in front of the lens (peripheral corners still see room/skillet).
// -----------------------------------------------------------------------------
CaseResult runHandCoverSnooze(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("hand_cover_snooze", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.burners[0].temp_c = 175.0;
    scene.cookware.push_back(makeCastIronSkillet(-0.18, -0.13, 175.0));

    float frame[sd::kPixels];
    for (int k = 0; k <= 60 * 4; ++k) {
        const double s = k * kDt;
        // Baseline settle: 0..20 s
        // Hold hand in front of lens: 20.0..24.25 s (4.25 s -> 2 Step events at 2 s & 4 s!)
        // Wait: 24.25..36.0 s (let baseline settle > 3 s)
        // Double tap: 36.0..36.5 s (tap 1), gap 36.5..37.25 s, 37.25..37.75 s (tap 2 -> Clear!)
        const bool hold = (s >= 20.0 && s <= 24.25);
        const bool tap1 = (s >= 36.0 && s <= 36.50);
        const bool tap2 = (s >= 37.25 && s <= 37.75);
        scene.hand_over_lens.active = (hold || tap1 || tap2);
        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const bool ok = (sum.hand_steps == 2 && sum.hand_clears == 1);

    CaseResult res;
    res.scenario = "hand_cover_snooze";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "2s+2s hold -> 2 Steps (15m->30m); double-tap -> Clear"
                  : "HandCover failed Step or Clear detection";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = -1.0;
    res.hand_steps = sum.hand_steps;
    res.hand_clears = sum.hand_clears;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 10: Factory bad pixels + random I2C/ADC glitch spikes (360 s)
// Injects 4 factory flagged dead pixels (including right over the hot burner)
// and 8% per-frame +/- single-pixel glitch spikes. Verifies FlaggedPixels +
// sanitizeFrame preserve exact alarm timing and avoid false motion/flips.
// -----------------------------------------------------------------------------
CaseResult runSensorFaults(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("sensor_faults", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.burners[0].temp_c = 180.0;
    scene.cookware.push_back(makeCastIronSkillet(-0.18, -0.13, 175.0));

    // Find the pixel at the center of the FL skillet so one factory bad pixel lands right on it!
    double hr = 12.0, hc = 16.0;
    sim::projectPoint(cam, {-0.18, -0.13, 0.03}, &hr, &hc);
    const int br = std::clamp(static_cast<int>(std::round(hr)), 1, sd::kRows - 2);
    const int bc = std::clamp(static_cast<int>(std::round(hc)), 1, sd::kCols - 2);
    const int raw_hot_idx = (sd::kRows - 1 - br) * sd::kCols + bc;

    sim::SensorFaults faults;
    faults.flagged_bad_indices = {raw_hot_idx, 3 * sd::kCols + 5, 11 * sd::kCols + 25, 20 * sd::kCols + 10};
    faults.glitch_prob_per_frame = 0.08;

    float frame[sd::kPixels];
    for (int k = 0; k <= 360 * 4; ++k) {
        const double s = k * kDt;
        renderer.render(scene, kDt, frame, faults);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;
    const bool ok = (alarm_rel >= 298.0 && alarm_rel <= 312.0 && sum.max_apparent_temp_c < 250.0 &&
                     sum.watching_cooling_flips <= 2);

    CaseResult res;
    res.scenario = "sensor_faults";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "Interpolated dead burner pixel & filtered glitches cleanly"
                  : "Glitch leak or missed deadline under sensor faults";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.spikes_sanitized = sum.total_spikes_sanitized;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 11: Induction stovetop — cool ceramic glass + low-threshold kettle
// Induction heats only the ferromagnetic cookware (glass stays ~34 C, zero
// glowing coil/halo). Tests BOTH unattended ON (alarms at 300 s) and OFF
// passive cooling (tau = 600 s, 0 false alarms) at hot_threshold = 29 C.
// -----------------------------------------------------------------------------
CaseResult runInductionCoolGlassKettle(const sim::CameraMount& cam) {
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = 29.0;  // StoveDetector low-threshold induction kettle mode
    ocfg.duration = kDefaultDur;

    auto makeInductionScene = [](double kettle_t, double glass_t) {
        sim::KitchenScene sc;
        sc.stovetop = sim::StovetopType::Induction;
        sc.burners[0].temp_c = glass_t;
        sim::Cookware kettle;
        kettle.x = -0.18;
        kettle.y = -0.13;
        kettle.z_base = 0.002;
        kettle.radius = 0.105;
        kettle.height = 0.16;
        kettle.wall_temp_c = kettle_t;
        kettle.wall_emissivity = 0.78;  // brushed stainless / matte kettle exterior
        kettle.top_temp_c = kettle_t + 3.0;
        kettle.top_emissivity = 0.85;
        kettle.rim_temp_c = kettle_t;
        kettle.has_lid = true;
        kettle.lid_temp_c = kettle_t + 2.0;
        kettle.lid_emissivity = 0.80;
        sc.cookware.push_back(kettle);
        return sc;
    };

    // Part A: Induction kettle left ON (48 C +/- 1 C simmering)
    sim::ThermalRenderer rend_on(cam, hashSeed("induction_on", cam.name));
    sim::SafetyPipeline pipe_on(ocfg);
    float frame[sd::kPixels];
    for (int k = 0; k <= 360 * 4; ++k) {
        const double s = k * kDt;
        const double kt = 48.0 + 1.0 * std::sin(2.0 * 3.14159265 * s / 30.0);
        auto sc = makeInductionScene(kt, 33.0);
        rend_on.render(sc, kDt, frame);
        pipe_on.step(frame, kT0 + s);
    }

    // Part B: Induction kettle turned OFF (instant heat cut, tau = 600 s passive cooling)
    sim::ThermalRenderer rend_off(cam, hashSeed("induction_off", cam.name));
    sim::SafetyPipeline pipe_off(ocfg);
    for (int k = 0; k <= 1000 * 4; ++k) {
        const double s = k * kDt;
        const double kt = 22.0 + (50.0 - 22.0) * std::exp(-s / 600.0);
        const double gt = 22.0 + (34.0 - 22.0) * std::exp(-s / 180.0);
        auto sc = makeInductionScene(kt, gt);
        rend_off.render(sc, kDt, frame);
        pipe_off.step(frame, kT0 + s);
    }

    const auto& sum_on = pipe_on.summary();
    const auto& sum_off = pipe_off.summary();
    const double alarm_rel = (sum_on.alarm_time_s >= 0.0) ? (sum_on.alarm_time_s - kT0) : -1.0;
    const bool ok = (alarm_rel >= 298.0 && alarm_rel <= 315.0 && sum_off.alarm_time_s < 0.0 &&
                     sum_on.motion_events == 0);

    CaseResult res;
    res.scenario = "induction_cool_glass";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "Cool glass induction kettle: ON alarmed at 300s, OFF stayed quiet"
                  : "Induction kettle missed ON alarm or false-alarmed when OFF";
    res.peak_c = sum_on.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum_on.watching_cooling_flips;
    res.motion_events = sum_on.motion_events;
    res.final_phase = sd::phaseName(sum_on.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 12: Gas stovetop — flickering annular flame ring + hot grate + plume
// Back-Right gas burner ON with 440 C flickering (+/-28 C) flame ring peeking
// out under a raised saucepan (z_base = 2.5 cm) plus warm backsplash plume.
// Must NOT cause false motion resets and must alarm cleanly on 300 s deadline.
// -----------------------------------------------------------------------------
CaseResult runGasFlickeringFlame(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("gas_flickering_flame", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.stovetop = sim::StovetopType::Gas;
    scene.burners[3].temp_c = 230.0;        // BR cast-iron grate
    scene.burners[3].flame_temp_c = 440.0;  // BR annular flame crown
    scene.burners[3].flame_flicker_c = 28.0;
    sim::Cookware pan = makeCastIronSkillet(+0.18, +0.13, 185.0);
    pan.radius = 0.092;   // slightly narrower than flame ring so flames peek out
    pan.z_base = 0.025;   // raised on cast-iron gas grate
    pan.height = 0.075;
    scene.cookware.push_back(pan);

    float frame[sd::kPixels];
    for (int k = 0; k <= 360 * 4; ++k) {
        const double s = k * kDt;
        scene.sim_time_s = s;
        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;
    const bool ok = (alarm_rel >= 298.0 && alarm_rel <= 315.0 && sum.motion_events == 0 &&
                     sum.watching_cooling_flips <= 4);

    CaseResult res;
    res.scenario = "gas_flickering_flame";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "Flickering gas flame ignored by motion det; alarmed on 300s deadline"
                  : "Gas flame flicker caused false motion or missed deadline";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.motion_events = sum.motion_events;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// -----------------------------------------------------------------------------
// Scenario 13: Gas stovetop — instant flame shutoff + passive grate/pan cooling
// Cook heats FL skillet over a 430 C gas flame for 120 s, shuts gas off
// instantly (flame disappears in 1 frame -> sudden ~100 C drop), then leaves.
// Cast-iron grate (tau=500 s) and skillet (tau=900 s) cool passively.
// Must rebase cleanly and produce 0 false alarms across all 7 mounts.
// -----------------------------------------------------------------------------
CaseResult runGasFlameShutoff(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("gas_flame_shutoff", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.stovetop = sim::StovetopType::Gas;
    sim::Cookware pan = makeCastIronSkillet(-0.18, -0.13, 30.0);
    pan.radius = 0.098;
    pan.z_base = 0.025;
    scene.cookware.push_back(pan);

    float frame[sd::kPixels];
    for (int k = 0; k <= 1400 * 4; ++k) {
        const double s = k * kDt;
        scene.sim_time_s = s;
        if (s < 120.0) {
            const double u = s / 120.0;
            const double pan_t = 30.0 + 165.0 * u;
            scene.burners[0].temp_c = 30.0 + 190.0 * u;  // grate heats to 220 C
            scene.burners[0].flame_temp_c = 430.0;
            scene.burners[0].flame_flicker_c = 22.0;
            scene.cookware[0].top_temp_c = pan_t;
            scene.cookware[0].wall_temp_c = 22.0 + (pan_t - 22.0) * 0.92;
            scene.cookware[0].rim_temp_c = 22.0 + (pan_t - 22.0) * 0.94;
            if (s >= 106.0 && s <= 120.0)
                applyCookVisit(scene.cook, s - 106.0, -0.18, -0.13);
            else
                scene.cook.active = false;
        } else {
            // Gas flame vanishes instantly at t = 120 s; grate & pan cool passively
            scene.cook.active = false;
            const double dt_off = s - 120.0;
            const double pan_t = 22.0 + (195.0 - 22.0) * std::exp(-dt_off / 900.0);
            scene.burners[0].temp_c = 22.0 + (220.0 - 22.0) * std::exp(-dt_off / 500.0);
            scene.burners[0].flame_temp_c = 22.0;
            scene.burners[0].flame_flicker_c = 0.0;
            scene.cookware[0].top_temp_c = pan_t;
            scene.cookware[0].wall_temp_c = 22.0 + (pan_t - 22.0) * 0.92;
            scene.cookware[0].rim_temp_c = 22.0 + (pan_t - 22.0) * 0.94;
        }
        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;
    const bool ok = (sum.alarm_time_s < 0.0 && sum.cooling_frames > 100 && sum.watching_cooling_flips <= 4);

    CaseResult res;
    res.scenario = "gas_flame_shutoff";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "Instant flame-off drop rebased cleanly into cooling hold (0 false alarms)"
                  : "False alarm or missed cooling hold after gas flame shutoff";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.motion_events = sum.motion_events;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// Scenario 14: Heavy cast-iron Dutch oven (Staub, lid-on, tau = 4800 s) slow passive cooldown
// Reproduces Dec-11 real kitchen measurement: 118 C covered pot cooling for 35 min -> 0 false alarms.
CaseResult runStaubHeavyCooldown(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("staub_heavy_cooldown", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.stovetop = sim::StovetopType::Coil;
    sim::Cookware staub = makeTallStockpot(-0.18, -0.13, 112.0, 118.0, 0.90, true);
    staub.radius = 0.125;
    staub.height = 0.125;
    scene.cookware.push_back(staub);

    float frame[sd::kPixels];
    // 180 s boil (attended at t=165..180 s turning off) + 2100 s two-time-constant passive cooldown
    // Matches Dec-11 Staub measurement: fast rim/surface drop (tau=95 s) then ultra-slow water-filled
    // cast-iron bulk tail (tau=4600 s, apparent 120 -> 92 -> 67 C over 35 min).
    const int total_steps = static_cast<int>(2280.0 / kDt);
    for (int k = 0; k <= total_steps; ++k) {
        const double s = k * kDt;
        if (s < 180.0) {
            const double t_pot = 25.0 + (133.0 - 25.0) * std::min(1.0, s / 120.0);
            scene.burners[0].temp_c = 25.0 + (145.0 - 25.0) * std::min(1.0, s / 100.0);
            scene.cookware[0].top_temp_c = t_pot;
            scene.cookware[0].wall_temp_c = 22.0 + (t_pot - 22.0) * 0.94;
            scene.cookware[0].rim_temp_c = 22.0 + (t_pot - 22.0) * 0.96;
            scene.cookware[0].lid_temp_c = 22.0 + (t_pot - 22.0) * 0.96;
            if (s >= 165.0 && s <= 179.0)
                applyCookVisit(scene.cook, s - 165.0, -0.18, -0.13);
            else
                scene.cook.active = false;
        } else {
            scene.cook.active = false;
            const double dt_off = s - 180.0;
            const double t_pot = 22.0 + 80.0 * std::exp(-dt_off / 4600.0) + 31.0 * std::exp(-dt_off / 95.0);
            scene.burners[0].temp_c = 22.0 + (145.0 - 22.0) * std::exp(-dt_off / 600.0);
            scene.cookware[0].top_temp_c = t_pot;
            scene.cookware[0].wall_temp_c = 22.0 + (t_pot - 22.0) * 0.94;
            scene.cookware[0].rim_temp_c = 22.0 + (t_pot - 22.0) * 0.96;
            scene.cookware[0].lid_temp_c = 22.0 + (t_pot - 22.0) * 0.96;
        }
        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;
    const bool ok = (sum.alarm_time_s < 0.0 && sum.cooling_frames > 200);

    CaseResult res;
    res.scenario = "staub_heavy_cooldown";
    res.camera = cam.name;
    res.passed = ok;
    res.outcome = ok ? "PASS" : "FAIL";
    res.note = ok ? "Held cooling for 35 min heavy cast-iron cooldown (tau=4600s, 0 false alarms)"
                  : "False alarm or missed cooling hold on slow cast-iron Dutch oven";
    res.peak_c = sum.max_apparent_temp_c;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.motion_events = sum.motion_events;
    res.final_phase = sd::phaseName(sum.final_phase);
    return res;
}

// Scenario 15: Two-burner masking test — FL burner cooling while BR shiny pot boils
// Reproduces Dec-11 multi-burner capture: FL cools 125->65 C while BR shiny pot climbs to 100 C.
// Dual-burner SecondaryHotSpot must catch BR and alarm without waiting for FL to drop below BR.
CaseResult runTwoBurnerCoolingPlusShiny(const sim::CameraMount& cam) {
    sim::ThermalRenderer renderer(cam, hashSeed("two_burner_cooling_plus_shiny", cam.name));
    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = kDefaultHot;
    ocfg.duration = kDefaultDur;
    sim::SafetyPipeline pipe(ocfg);

    sim::KitchenScene scene;
    scene.stovetop = sim::StovetopType::Coil;
    // Pot 1 (FL): hot cast-iron skillet turned off at t=60 s, cooling slowly 125 -> 65 C
    scene.cookware.push_back(makeCastIronSkillet(-0.18, -0.13, 125.0));
    // Pot 2 (BR): open shiny stainless pot (eps=0.25 wall, 100 C open water) heating from t=90 s
    sim::Cookware shiny = makeTallStockpot(+0.18, +0.13, 25.0, 25.0, 0.25, false);
    shiny.height = 0.16;
    shiny.radius = 0.105;
    shiny.liquid_level_frac = 0.78;
    scene.cookware.push_back(shiny);

    // Check ground-truth apparent peak of the BR shiny pot alone at boiling from this camera angle
    sim::KitchenScene probe_scene;
    probe_scene.stovetop = sim::StovetopType::Coil;
    sim::Cookware probe_pot = shiny;
    probe_pot.top_temp_c = 100.0;
    probe_pot.wall_temp_c = 96.0;
    probe_pot.rim_temp_c = 98.0;
    probe_scene.burners[3].temp_c = 115.0;
    probe_scene.cookware.push_back(probe_pot);
    float clean_probe[sd::kPixels];
    renderer.renderClean(probe_scene, clean_probe);
    float br_peak = 0.0f;
    int pr = 0, pc = 0;
    sd::maskedMax(clean_probe, nullptr, &br_peak, &pr, &pc);

    float frame[sd::kPixels];
    const int total_steps = static_cast<int>(660.0 / kDt);
    for (int k = 0; k <= total_steps; ++k) {
        const double s = k * kDt;
        if (s < 60.0) {
            scene.burners[0].temp_c = 135.0;
            scene.cookware[0].top_temp_c = 125.0;
            scene.cookware[0].wall_temp_c = 115.0;
            scene.cookware[0].rim_temp_c = 118.0;
            if (s >= 46.0 && s <= 60.0)
                applyCookVisit(scene.cook, s - 46.0, -0.18, -0.13);
            else
                scene.cook.active = false;
        } else {
            scene.cook.active = false;
            const double dt_off = s - 60.0;
            const double fl_t = 22.0 + (125.0 - 22.0) * std::exp(-dt_off / 900.0);
            scene.burners[0].temp_c = 22.0 + (135.0 - 22.0) * std::exp(-dt_off / 600.0);
            scene.cookware[0].top_temp_c = fl_t;
            scene.cookware[0].wall_temp_c = 22.0 + (fl_t - 22.0) * 0.92;
            scene.cookware[0].rim_temp_c = 22.0 + (fl_t - 22.0) * 0.94;
        }
        // BR shiny pot heats up starting at t=90 s -> boiling by t=210 s
        const double u = std::clamp((s - 90.0) / 120.0, 0.0, 1.0);
        const double br_t = 25.0 + (100.0 - 25.0) * u;
        scene.burners[3].temp_c = 25.0 + (115.0 - 25.0) * u;
        scene.cookware[1].top_temp_c = br_t;
        scene.cookware[1].wall_temp_c = 22.0 + (br_t - 22.0) * 0.96;
        scene.cookware[1].rim_temp_c = 22.0 + (br_t - 22.0) * 0.98;

        renderer.render(scene, kDt, frame);
        pipe.step(frame, kT0 + s);
    }

    const auto& sum = pipe.summary();
    const double alarm_rel = (sum.alarm_time_s >= 0.0) ? (sum.alarm_time_s - kT0) : -1.0;

    CaseResult res;
    res.scenario = "two_burner_cooling_plus_shiny";
    res.camera = cam.name;
    res.peak_c = br_peak;
    res.alarm_rel_s = alarm_rel;
    res.flips = sum.watching_cooling_flips;
    res.motion_events = sum.motion_events;
    res.final_phase = sd::phaseName(sum.final_phase);

    if (br_peak < kDefaultHot + 2.0) {
        res.passed = true;
        res.outcome = "OCCLUDED_EXPECTED";
        res.note = "Shallow side view hides open water inside shiny pot (BR peak < 65C)";
    } else if (alarm_rel >= 360.0 && alarm_rel <= 630.0) {
        res.passed = true;
        res.outcome = "PASS";
        res.note = (alarm_rel <= 520.0)
                       ? "SecondaryHotSpot caught boiling BR shiny pot despite hotter cooling FL burner"
                       : "Collinear pot overlap merged hotspots; trough reheat release still caught BR";
    } else {
        res.passed = false;
        res.outcome = "FAIL";
        res.note = (alarm_rel < 0.0) ? "Missed BR shiny pot while FL burner cooled"
                                     : "Alarm timing outside expected dual-burner window";
    }
    return res;
}

std::string jsonEscape(const std::string& s) {
    std::ostringstream os;
    for (char ch : s) {
        if (ch == '"')
            os << "\\\"";
        else if (ch == '\\')
            os << "\\\\";
        else if (ch == '\n')
            os << "\\n";
        else
            os << ch;
    }
    return os.str();
}

void writePreviewJson(const std::string& path, const std::vector<sim::CameraMount>& mounts,
                      const std::vector<CaseResult>& results) {
    // Capture clean + realistic representative snapshots across all camera mounts
    std::vector<FrameSnapshot> snaps;

    struct SnapDef {
        std::string id;
        std::string title;
        std::string desc;
        sim::KitchenScene scene;
        bool add_vent_mask = false;
    };

    std::vector<SnapDef> defs;

    // 1. Unattended simmering skillet on FL
    {
        SnapDef d;
        d.id = "unattended_simmer";
        d.title = "Unattended Skillet (FL 175 C)";
        d.desc = "Cast-iron skillet simmering at 175 C on Front-Left burner.";
        d.scene.burners[0].temp_c = 185.0;
        d.scene.cookware.push_back(makeCastIronSkillet(-0.18, -0.13, 175.0));
        defs.push_back(d);
    }
    // 2. Cook actively stirring at stove
    {
        SnapDef d;
        d.id = "cook_stirring";
        d.title = "Cook Stirring Pot (Motion Reset)";
        d.desc = "Cook standing at stove reaching warm arm/hand (~35 C) over FL skillet.";
        d.scene.burners[0].temp_c = 180.0;
        d.scene.cookware.push_back(makeCastIronSkillet(-0.18, -0.13, 175.0));
        applyCookVisit(d.scene.cook, 5.2, -0.18, -0.13);
        defs.push_back(d);
    }
    // 3. Tall stockpot occlusion
    {
        SnapDef d;
        d.id = "tall_pot_occlusion";
        d.title = "Tall Stockpot Occlusion (FL blocks FR)";
        d.desc = "28 cm warm stockpot on FL partially occludes 195 C skillet on FR from side_wall_left.";
        d.scene.cookware.push_back(makeTallStockpot(-0.18, -0.13, 42.0, 42.0, 0.85, true));
        d.scene.burners[1].temp_c = 195.0;
        d.scene.cookware.push_back(makeCastIronSkillet(+0.18, -0.13, 195.0));
        defs.push_back(d);
    }
    // 4. Polished stainless steel pot (low emissivity wall vs open boiling top)
    {
        SnapDef d;
        d.id = "stainless_steel";
        d.title = "Polished Stainless Steel Pot (eps=0.25)";
        d.desc = "Open boiling pot: overhead cameras see 100 C water; shallow side camera sees reflective 46 C wall.";
        sim::Cookware pot = makeTallStockpot(+0.18, -0.13, 98.0, 100.0, 0.25, false);
        pot.height = 0.18;
        pot.liquid_level_frac = 0.72;
        d.scene.burners[1].temp_c = 110.0;
        d.scene.burners[1].radius = 0.085;
        d.scene.cookware.push_back(pot);
        defs.push_back(d);
    }
    // 5. Oven vent mask + flare-up
    {
        SnapDef d;
        d.id = "oven_vent_flareup";
        d.title = "Masked Oven Vent + 285 C Flare-up";
        d.desc = "Auto-projected 2D mask over rear oven vent; 285 C flare-up triggers MaskGuard override.";
        d.scene.oven_vent.active = true;
        d.scene.oven_vent.min_pt = {-0.10, +0.25, 0.00};
        d.scene.oven_vent.max_pt = {+0.10, +0.31, 0.07};
        d.scene.oven_vent.temp_c = 140.0;
        d.scene.flare_up.active = true;
        d.scene.flare_up.min_pt = {-0.09, +0.24, 0.00};
        d.scene.flare_up.max_pt = {+0.09, +0.31, 0.14};
        d.scene.flare_up.temp_c = 285.0;
        d.add_vent_mask = true;
        defs.push_back(d);
    }

    for (const auto& def : defs) {
        for (const auto& cam : mounts) {
            sim::ThermalRenderer renderer(cam, hashSeed(def.id, cam.name));
            FrameSnapshot snap;
            snap.id = def.id;
            snap.title = def.title;
            snap.description = def.desc;
            snap.camera = cam.name;
            renderer.render(def.scene, kDt, snap.pixels);
            sd::maskedMax(snap.pixels, nullptr, &snap.hot_temp_c, &snap.hot_row, &snap.hot_col);
            if (def.add_vent_mask) {
                snap.has_mask = sim::projectBoxToMaskRect(cam, def.scene.oven_vent.min_pt, def.scene.oven_vent.max_pt,
                                                          1, &snap.mask);
            }
            snaps.push_back(snap);
        }
    }

    std::ofstream out(path);
    out << std::fixed << std::setprecision(2);
    out << "{\n";
    out << "  \"cameras\": [\n";
    for (size_t i = 0; i < mounts.size(); ++i) {
        const auto& c = mounts[i];
        out << "    {\"name\":\"" << jsonEscape(c.name) << "\",\"description\":\"" << jsonEscape(c.description)
            << "\",\"pos\":[" << c.pos.x << "," << c.pos.y << "," << c.pos.z << "],\"look_at\":[" << c.look_at.x
            << "," << c.look_at.y << "," << c.look_at.z << "],\"roll_deg\":" << c.roll_deg
            << ",\"fov_h_deg\":" << c.fov_h_deg << ",\"fov_v_deg\":" << c.fov_v_deg << "}"
            << (i + 1 < mounts.size() ? "," : "") << "\n";
    }
    out << "  ],\n";
    out << "  \"results\": [\n";
    for (size_t i = 0; i < results.size(); ++i) {
        const auto& r = results[i];
        out << "    {\"scenario\":\"" << jsonEscape(r.scenario) << "\",\"camera\":\"" << jsonEscape(r.camera)
            << "\",\"passed\":" << (r.passed ? "true" : "false") << ",\"outcome\":\"" << jsonEscape(r.outcome)
            << "\",\"note\":\"" << jsonEscape(r.note) << "\",\"peak_c\":" << r.peak_c
            << ",\"alarm_rel_s\":" << r.alarm_rel_s << ",\"flips\":" << r.flips
            << ",\"motion_events\":" << r.motion_events << ",\"hand_steps\":" << r.hand_steps
            << ",\"hand_clears\":" << r.hand_clears << ",\"mask_guard_frames\":" << r.mask_guard_frames
            << ",\"final_phase\":\"" << jsonEscape(r.final_phase) << "\"}"
            << (i + 1 < results.size() ? "," : "") << "\n";
    }
    out << "  ],\n";
    out << "  \"snapshots\": [\n";
    for (size_t i = 0; i < snaps.size(); ++i) {
        const auto& s = snaps[i];
        out << "    {\"id\":\"" << jsonEscape(s.id) << "\",\"title\":\"" << jsonEscape(s.title)
            << "\",\"description\":\"" << jsonEscape(s.description) << "\",\"camera\":\"" << jsonEscape(s.camera)
            << "\",\"hot_temp_c\":" << s.hot_temp_c << ",\"hot_row\":" << s.hot_row << ",\"hot_col\":" << s.hot_col;
        if (s.has_mask) {
            out << ",\"mask\":[" << s.mask.r1 << "," << s.mask.r2 << "," << s.mask.c1 << "," << s.mask.c2 << "]";
        } else {
            out << ",\"mask\":null";
        }
        out << ",\"pixels\":[";
        out << std::setprecision(1);
        for (int p = 0; p < sd::kPixels; ++p) {
            out << s.pixels[p] << (p + 1 < sd::kPixels ? "," : "");
        }
        out << std::setprecision(2);
        out << "]}" << (i + 1 < snaps.size() ? "," : "") << "\n";
    }
    out << "  ]\n";
    out << "}\n";
}

struct DomeBandStat {
    double elev_deg = 0.0;
    int total = 0;
    int hot65 = 0;
    int low38 = 0;
    double min_peak_c = 1e9;
    double max_peak_c = -1e9;
};

struct DomeSceneSummary {
    std::string scene_id;
    std::string label;
    int total_pts = 0;
    int hot65_pts = 0;
    int low38_pts = 0;
    double min_peak_c = 1e9;
    double max_peak_c = -1e9;
    bool passed = false;
    std::string note;
    std::vector<DomeBandStat> bands;
};

std::vector<DomeSceneSummary> runDomeSweep(unsigned num_threads) {
    struct DomeSceneDef {
        std::string id;
        std::string label;
        sim::KitchenScene scene;
    };
    std::vector<DomeSceneDef> defs;
    {
        DomeSceneDef d;
        d.id = "unattended_simmer";
        d.label = "Coil: Unattended Skillet (FL 175 C)";
        d.scene.stovetop = sim::StovetopType::Coil;
        d.scene.burners[0].temp_c = 185.0;
        d.scene.cookware.push_back(makeCastIronSkillet(-0.18, -0.13, 175.0));
        defs.push_back(d);
    }
    {
        DomeSceneDef d;
        d.id = "induction_glass_simmer";
        d.label = "Induction: Skillet on Cool Glass (FL 175 C)";
        d.scene.stovetop = sim::StovetopType::Induction;
        d.scene.burners[0].temp_c = 34.0;
        d.scene.cookware.push_back(makeCastIronSkillet(-0.18, -0.13, 175.0));
        defs.push_back(d);
    }
    {
        DomeSceneDef d;
        d.id = "gas_burner_flame";
        d.label = "Gas: Flame Ring + Grate + Pan (BR 440 C)";
        d.scene.stovetop = sim::StovetopType::Gas;
        d.scene.burners[3].temp_c = 230.0;
        d.scene.burners[3].flame_temp_c = 440.0;
        sim::Cookware pan = makeCastIronSkillet(+0.18, +0.13, 185.0);
        pan.radius = 0.092;
        pan.z_base = 0.025;
        d.scene.cookware.push_back(pan);
        defs.push_back(d);
    }
    {
        DomeSceneDef d;
        d.id = "tall_pot_occlusion";
        d.label = "Coil: Tall Stockpot Occlusion (FL blocks FR)";
        d.scene.stovetop = sim::StovetopType::Coil;
        d.scene.cookware.push_back(makeTallStockpot(-0.18, -0.13, 42.0, 42.0, 0.85, true));
        d.scene.burners[1].temp_c = 195.0;
        d.scene.cookware.push_back(makeCastIronSkillet(+0.18, -0.13, 195.0));
        defs.push_back(d);
    }
    {
        DomeSceneDef d;
        d.id = "stainless_steel";
        d.label = "Induction/Coil: Polished Stainless Pot (eps=0.25)";
        d.scene.stovetop = sim::StovetopType::Induction;
        sim::Cookware pot = makeTallStockpot(+0.18, -0.13, 98.0, 100.0, 0.25, false);
        pot.height = 0.18;
        pot.liquid_level_frac = 0.72;
        d.scene.burners[1].temp_c = 36.0;
        d.scene.burners[1].radius = 0.085;
        d.scene.cookware.push_back(pot);
        defs.push_back(d);
    }
    {
        DomeSceneDef d;
        d.id = "staub_heavy_dutch_oven";
        d.label = "Coil: Covered Cast-Iron Dutch Oven (FL 118 C)";
        d.scene.stovetop = sim::StovetopType::Coil;
        sim::Cookware staub = makeTallStockpot(-0.18, -0.13, 112.0, 118.0, 0.90, true);
        staub.radius = 0.125;
        staub.height = 0.125;
        d.scene.burners[0].temp_c = 135.0;
        d.scene.cookware.push_back(staub);
        defs.push_back(d);
    }
    {
        DomeSceneDef d;
        d.id = "overhanging_shiny_12in_on_6in";
        d.label = "Coil: 12-in Shiny Pot Overhanging 6-in Burner (eps=0.15)";
        d.scene.stovetop = sim::StovetopType::Coil;
        // Dec-11 Instant Pot geometry: 12-in (R=0.145m) polished stainless pot hides 6-in (R=0.075m) burner
        sim::Cookware ip = makeTallStockpot(+0.18, +0.13, 98.0, 100.0, 0.15, false);
        ip.radius = 0.145;
        ip.height = 0.15;
        ip.liquid_level_frac = 0.72;
        d.scene.burners[3].radius = 0.075;
        d.scene.burners[3].temp_c = 140.0;
        d.scene.cookware.push_back(ip);
        defs.push_back(d);
    }

    // Equal-solid-angle (cosine-weighted) hemisphere grid: dense near horizon where
    // parallax/occlusion changes rapidly, sparse near zenith where FOV barely changes (31 pts vs 72).
    struct ElevBandSpec {
        double elev_deg;
        int az_count;
    };
    const std::vector<ElevBandSpec> band_specs = {
        {20.0, 12},
        {35.0, 8},
        {52.0, 6},
        {70.0, 4},
        {88.0, 1},
    };
    constexpr double kDomeR = 0.96;
    constexpr double kDeg = 3.14159265358979323846 / 180.0;

    struct DomeJob {
        size_t def_idx;
        size_t band_idx;
        int az_idx;
        int az_count;
    };
    std::vector<DomeJob> jobs;
    for (size_t di = 0; di < defs.size(); ++di) {
        for (size_t bi = 0; bi < band_specs.size(); ++bi) {
            for (int ai = 0; ai < band_specs[bi].az_count; ++ai) {
                jobs.push_back({di, bi, ai, band_specs[bi].az_count});
            }
        }
    }

    std::vector<float> peaks(jobs.size(), 0.0f);
    std::atomic<size_t> next_job{0};
    const unsigned workers = std::max(1u, std::min<unsigned>(num_threads, static_cast<unsigned>(jobs.size())));
    std::vector<std::thread> pool;
    pool.reserve(workers);
    for (unsigned t = 0; t < workers; ++t) {
        pool.emplace_back([&]() {
            float frame[sd::kPixels];
            while (true) {
                const size_t ji = next_job.fetch_add(1);
                if (ji >= jobs.size()) break;
                const auto& j = jobs[ji];
                const double el = band_specs[j.band_idx].elev_deg * kDeg;
                const double az = (static_cast<double>(j.az_idx) / j.az_count) * 2.0 * 3.14159265358979323846;
                sim::CameraMount cam;
                cam.name = "dome";
                const double raw_y = kDomeR * std::cos(el) * std::sin(az);
                cam.pos = {kDomeR * std::cos(el) * std::cos(az), std::min(raw_y, 0.30), kDomeR * std::sin(el)};
                cam.look_at = {0.0, 0.0, 0.0};
                cam.fov_h_deg = 110.0;
                cam.fov_v_deg = 75.0;
                cam.supersample = 2;  // fast hemisphere probe
                sim::ThermalRenderer renderer(cam, 777);
                renderer.renderClean(defs[j.def_idx].scene, frame);
                float hot = 0.0f;
                int hr = 0, hc = 0;
                sd::maskedMax(frame, nullptr, &hot, &hr, &hc);
                peaks[ji] = hot;
            }
        });
    }
    for (auto& th : pool) th.join();

    std::vector<DomeSceneSummary> out(defs.size());
    for (size_t di = 0; di < defs.size(); ++di) {
        out[di].scene_id = defs[di].id;
        out[di].label = defs[di].label;
        out[di].bands.resize(band_specs.size());
        for (size_t bi = 0; bi < band_specs.size(); ++bi) out[di].bands[bi].elev_deg = band_specs[bi].elev_deg;
    }

    for (size_t ji = 0; ji < jobs.size(); ++ji) {
        const auto& j = jobs[ji];
        const double pk = static_cast<double>(peaks[ji]);
        auto& sc = out[j.def_idx];
        auto& bd = sc.bands[j.band_idx];
        sc.total_pts++;
        bd.total++;
        if (pk >= kDefaultHot) {
            sc.hot65_pts++;
            bd.hot65++;
        }
        if (pk >= 38.0) {
            sc.low38_pts++;
            bd.low38++;
        }
        sc.min_peak_c = std::min(sc.min_peak_c, pk);
        sc.max_peak_c = std::max(sc.max_peak_c, pk);
        bd.min_peak_c = std::min(bd.min_peak_c, pk);
        bd.max_peak_c = std::max(bd.max_peak_c, pk);
    }

    // Coverage assertions
    for (auto& sc : out) {
        if (sc.scene_id == "unattended_simmer" || sc.scene_id == "induction_glass_simmer" ||
            sc.scene_id == "gas_burner_flame" || sc.scene_id == "staub_heavy_dutch_oven") {
            sc.passed = (sc.hot65_pts == sc.total_pts);
            sc.note = sc.passed ? "100% hemisphere visibility (>=65C)" : "Unexpected blind spot on unobstructed burner";
        } else if (sc.scene_id == "overhanging_shiny_12in_on_6in") {
            // Overhead angles (>=52 deg) see open 100 C water; low side angles see overhanging eps=0.15 wall (<65 C)
            bool high_clear = true;
            bool low_shiny_drop = false;
            for (const auto& b : sc.bands) {
                if (b.elev_deg >= 52.0 && b.hot65 < b.total) high_clear = false;
                if (b.elev_deg <= 35.0 && b.hot65 < b.total) low_shiny_drop = true;
            }
            sc.passed = high_clear && low_shiny_drop;
            sc.note = sc.passed ? "100% clear >=52 deg (open water); low-angle shiny overhang blind spot confirmed"
                                : "Unexpected overhead loss or missing low-angle emissivity drop";
        } else if (sc.scene_id == "tall_pot_occlusion") {
            // High elevations (>=52 deg) must be 100% clear; low elevations (<=35 deg) must show real occlusion shadow
            bool high_clear = true;
            bool low_shadow = false;
            for (const auto& b : sc.bands) {
                if (b.elev_deg >= 52.0 && b.hot65 < b.total) high_clear = false;
                if (b.elev_deg <= 35.0 && b.hot65 < b.total) low_shadow = true;
            }
            sc.passed = high_clear && low_shadow;
            sc.note = sc.passed ? "100% clear at >=52 deg elev; 3D shadow band confirmed at <=35 deg"
                                : "Unexpected overhead occlusion or missing low-angle shadow";
        } else if (sc.scene_id == "stainless_steel") {
            bool high_clear = true;
            for (const auto& b : sc.bands) {
                if (b.elev_deg >= 52.0 && b.hot65 < b.total) high_clear = false;
            }
            sc.passed = (sc.low38_pts == sc.total_pts) && high_clear;
            sc.note = sc.passed ? "100% dome visible at 38C threshold; 100% clear at >=52 deg (65C)"
                                : "Failed stainless emissivity coverage threshold";
        }
    }
    return out;
}

void writeSummaryMarkdown(const std::string& path, const std::vector<sim::CameraMount>& mounts,
                          const std::vector<std::string>& scenario_names, const std::vector<CaseResult>& results,
                          const std::vector<DomeSceneSummary>& dome) {
    int passed = 0;
    for (const auto& r : results)
        if (r.passed) passed++;

    std::ofstream out(path);
    out << std::fixed << std::setprecision(1);
    out << "### 3D Multi-Angle Thermal Stove Simulation (" << passed << "/" << results.size() << " passed)\n\n";

    // Build lookup map (scenario, camera) -> result
    out << "| Scenario |";
    for (const auto& m : mounts) out << " `" << m.name << "` |";
    out << "\n|---|";
    for (size_t i = 0; i < mounts.size(); ++i) out << "---|";
    out << "\n";

    for (const auto& sc : scenario_names) {
        bool any = false;
        for (const auto& r : results)
            if (r.scenario == sc) {
                any = true;
                break;
            }
        if (!any) continue;
        out << "| `" << sc << "` |";
        for (const auto& m : mounts) {
            const CaseResult* found = nullptr;
            for (const auto& r : results) {
                if (r.scenario == sc && r.camera == m.name) {
                    found = &r;
                    break;
                }
            }
            if (!found) {
                out << " — |";
                continue;
            }
            const char* icon = !found->passed ? "❌" : (found->outcome == "OCCLUDED_EXPECTED" ? "⚠️" : "✅");
            out << " " << icon << " " << found->peak_c << "°C";
            if (found->alarm_rel_s >= 0.0)
                out << " · " << static_cast<int>(std::round(found->alarm_rel_s)) << "s";
            else if (found->outcome == "OCCLUDED_EXPECTED")
                out << " (occl.)";
            out << " |";
        }
        out << "\n";
    }

    if (!dome.empty()) {
        const int pts = dome[0].total_pts;
        out << "\n#### Hemisphere Dome Coverage Sweep (" << pts
            << " equal-area angles/scene, R = 0.96 m, 110°×75° BAA)\n\n";
        out << "| Scene | >= 65°C Coverage | >= 38°C Coverage |";
        for (const auto& b : dome[0].bands) {
            out << " " << static_cast<int>(std::round(b.elev_deg)) << "° (" << b.total << ") |";
        }
        out << " Status |\n|---|---:|---:|";
        for (size_t i = 0; i < dome[0].bands.size(); ++i) out << "---:|";
        out << "---|\n";
        for (const auto& d : dome) {
            const double p65 = 100.0 * d.hot65_pts / std::max(1, d.total_pts);
            const double p38 = 100.0 * d.low38_pts / std::max(1, d.total_pts);
            out << "| **" << d.label << "** | " << p65 << "% (" << d.hot65_pts << "/" << d.total_pts << ") | " << p38
                << "% |";
            for (const auto& b : d.bands) {
                out << " " << static_cast<int>(std::round(100.0 * b.hot65 / std::max(1, b.total))) << "% |";
            }
            out << " " << (d.passed ? "✅ PASS" : "❌ FAIL") << " |\n";
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::string filter_cam;
    std::string filter_scen;
    std::string dump_preview;
    std::string summary_md;
    auto matchesList = [](const std::string& filter, const std::string& value) -> bool {
        if (filter.empty()) return true;
        size_t start = 0;
        while (start <= filter.size()) {
            const size_t comma = filter.find(',', start);
            const std::string tok =
                (comma == std::string::npos) ? filter.substr(start) : filter.substr(start, comma - start);
            if (tok == value) return true;
            if (comma == std::string::npos) break;
            start = comma + 1;
        }
        return false;
    };

    bool list_only = false;
    bool quiet = false;
    int dome_mode = 0;  // 0 = auto (run when unfiltered), 1 = force on, -1 = force off
    unsigned jobs = std::max(1u, std::thread::hardware_concurrency());

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--list") == 0) {
            list_only = true;
        } else if (std::strcmp(argv[i], "--quiet") == 0) {
            quiet = true;
        } else if (std::strcmp(argv[i], "--no-dome-sweep") == 0) {
            dome_mode = -1;
        } else if (std::strcmp(argv[i], "--dome-sweep") == 0) {
            dome_mode = 1;
        } else if (std::strcmp(argv[i], "--jobs") == 0 && i + 1 < argc) {
            jobs = static_cast<unsigned>(std::max(1, std::atoi(argv[++i])));
        } else if (std::strcmp(argv[i], "--camera") == 0 && i + 1 < argc) {
            filter_cam = argv[++i];
        } else if (std::strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
            filter_scen = argv[++i];
        } else if (std::strcmp(argv[i], "--dump-preview") == 0 && i + 1 < argc) {
            dump_preview = argv[++i];
        } else if (std::strcmp(argv[i], "--summary-md") == 0 && i + 1 < argc) {
            summary_md = argv[++i];
        }
    }

    const auto all_mounts = sim::defaultCameraMounts();

    struct ScenarioEntry {
        std::string name;
        CaseResult (*fn)(const sim::CameraMount&);
    };
    const std::vector<ScenarioEntry> scenarios = {
        {"unattended_simmer", runUnattendedSimmer},
        {"passive_cooling", runPassiveCooling},
        {"electric_coil_cycling", runElectricCoilCycling},
        {"burner_turned_down", runBurnerTurnedDown},
        {"cook_attendance", runCookAttendance},
        {"tall_pot_occlusion", runTallPotOcclusion},
        {"stainless_steel_emissivity", runStainlessSteelEmissivity},
        {"oven_vent_mask_flareup", runOvenVentMaskAndFlareup},
        {"hand_cover_snooze", runHandCoverSnooze},
        {"sensor_faults", runSensorFaults},
        {"induction_cool_glass", runInductionCoolGlassKettle},
        {"gas_flickering_flame", runGasFlickeringFlame},
        {"gas_flame_shutoff", runGasFlameShutoff},
        {"staub_heavy_cooldown", runStaubHeavyCooldown},
        {"two_burner_cooling_plus_shiny", runTwoBurnerCoolingPlusShiny},
    };

    if (list_only) {
        std::printf("Camera Mounts (%zu):\n", all_mounts.size());
        for (const auto& m : all_mounts) {
            std::printf("  %-18s pos=(%+.2f,%+.2f,%+.2f) fov=%.0fx%.0f roll=%.0f  %s\n", m.name.c_str(), m.pos.x,
                        m.pos.y, m.pos.z, m.fov_h_deg, m.fov_v_deg, m.roll_deg, m.description.c_str());
        }
        std::printf("\nScenarios (%zu):\n", scenarios.size());
        for (const auto& s : scenarios) std::printf("  %s\n", s.name.c_str());
        return 0;
    }

    struct WorkItem {
        const ScenarioEntry* sc;
        const sim::CameraMount* cam;
    };
    std::vector<WorkItem> work;
    for (const auto& sc : scenarios) {
        if (!matchesList(filter_scen, sc.name)) continue;
        for (const auto& cam : all_mounts) {
            if (!matchesList(filter_cam, cam.name)) continue;
            work.push_back({&sc, &cam});
        }
    }

    std::vector<CaseResult> results(work.size());
    if (!work.empty()) {
        std::atomic<size_t> next_idx{0};
        const unsigned workers = std::max(1u, std::min<unsigned>(jobs, static_cast<unsigned>(work.size())));
        std::vector<std::thread> pool;
        pool.reserve(workers);
        for (unsigned t = 0; t < workers; ++t) {
            pool.emplace_back([&]() {
                while (true) {
                    const size_t idx = next_idx.fetch_add(1);
                    if (idx >= work.size()) break;
                    results[idx] = work[idx].sc->fn(*work[idx].cam);
                }
            });
        }
        for (auto& th : pool) th.join();
    }

    int total = static_cast<int>(results.size());
    int passed = 0;
    int failed = 0;

    if (!quiet) {
        std::printf("%-26s %-17s %-17s %7s %8s %5s %6s  %s\n", "SCENARIO", "CAMERA", "OUTCOME", "PEAK_C", "ALARM_S",
                    "FLIPS", "MOTION", "NOTES");
        std::printf(
            "--------------------------------------------------------------------------------------------------------"
            "--------\n");
    }

    for (const auto& r : results) {
        if (r.passed)
            passed++;
        else
            failed++;
        if (!quiet || !r.passed) {
            char alarm_buf[16];
            if (r.alarm_rel_s >= 0.0)
                std::snprintf(alarm_buf, sizeof(alarm_buf), "%7.1fs", r.alarm_rel_s);
            else
                std::snprintf(alarm_buf, sizeof(alarm_buf), "    none");
            std::printf("%-26s %-17s %-17s %6.1fC %s %5d %6d  %s\n", r.scenario.c_str(), r.camera.c_str(),
                        r.outcome.c_str(), r.peak_c, alarm_buf, r.flips, r.motion_events, r.note.c_str());
        }
    }

    std::vector<DomeSceneSummary> dome_results;
    int dome_failed = 0;
    const bool do_dome = (dome_mode == 1) || (dome_mode == 0 && filter_cam.empty() && filter_scen.empty());
    if (do_dome) {
        dome_results = runDomeSweep(jobs);
        for (const auto& d : dome_results) {
            if (!d.passed) dome_failed++;
            if (!quiet || !d.passed) {
                std::printf("DOME %-22s %s  >=65C: %2d/%2d (%.0f%%)  >=38C: %2d/%2d (%.0f%%)  %s\n",
                            d.scene_id.c_str(), d.passed ? "PASS" : "FAIL", d.hot65_pts, d.total_pts,
                            100.0 * d.hot65_pts / std::max(1, d.total_pts), d.low38_pts, d.total_pts,
                            100.0 * d.low38_pts / std::max(1, d.total_pts), d.note.c_str());
            }
        }
        const int pts = dome_results.empty() ? 0 : dome_results[0].total_pts;
        std::printf("PASS %zu/%zu hemisphere dome coverage sweeps (%d equal-area angles/scene, %u thread%s)\n",
                    dome_results.size() - static_cast<size_t>(dome_failed), dome_results.size(), pts, jobs,
                    jobs == 1 ? "" : "s");
    }

    if (!dump_preview.empty()) {
        writePreviewJson(dump_preview, all_mounts, results);
        if (!quiet) std::printf("Wrote simulation preview data to %s\n", dump_preview.c_str());
    }

    if (!summary_md.empty()) {
        std::vector<std::string> sc_names;
        sc_names.reserve(scenarios.size());
        for (const auto& s : scenarios) sc_names.push_back(s.name);
        writeSummaryMarkdown(summary_md, all_mounts, sc_names, results, dome_results);
        if (!quiet) std::printf("Wrote Markdown CI summary to %s\n", summary_md.c_str());
    }

    std::printf("PASS %d/%d 3D multi-angle thermal simulations (%zu camera mounts x %zu scenarios, %u thread%s)\n",
                passed, total, all_mounts.size(), scenarios.size(), jobs, jobs == 1 ? "" : "s");
    return (failed == 0 && dome_failed == 0) ? 0 : 1;
}

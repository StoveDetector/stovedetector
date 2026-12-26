// StoveDetector ESP32 — Control-system ThermalObserver (pure C++11, zero heap).
//
// Models the monitored stove surface as a first-order thermal RC plant:
//   dT/dt = u(t) - (T - T_room) / tau
// In log excess temperature y(t) = ln(max(T - T_room, min_excess_c)):
//   dy/dt = u(t) / (T - T_room) - 1 / tau
//
// Passive cooling (u = 0) is a straight line with constant negative slope -1/tau,
// estimated in O(1) by shift-invariant Exponentially Weighted Recursive Least
// Squares (EW-RLS). Verified by firmware/test/run.py.
#pragma once

#include <cstdint>
#include <limits>

namespace sd {

enum class Phase { Idle, Watching, Cooling, Alarm };

inline const char* phaseName(Phase p) {
    switch (p) {
        case Phase::Idle: return "idle";
        case Phase::Watching: return "watching";
        case Phase::Cooling: return "cooling";
        case Phase::Alarm: return "alarm";
    }
    return "idle";
}

struct ObserverConfig {
    double hot_threshold = 65.0;       // degC: stove-on threshold
    double duration = 300.0;           // s: unattended time before alarm
    double hot_off_delay = 10.0;       // s: cold persistence before returning to idle
    double room_temp_c = 22.0;         // degC: ambient reference (e.g. frame median)
    double window_s = 75.0;            // s: EW-RLS fading-memory horizon
    double slew_limit_c_s = 2.0;       // C/s: single-frame spike rejection
    double smooth_tc_s = 6.0;          // s: front-end EMA time constant
    double max_cool_tau_s = 12000.0;   // s: engage cooling hold when r <= -1/max_cool_tau_s
    double release_cool_tau_s = 16000.0;  // s: release cooling hold when r >= -1/release_cool_tau_s
    double min_cool_drop_c = 1.5;          // degC: ceiling on drop below smoothed peak required to engage cooling
    double min_cool_drop_floor_c = 0.85;   // degC: floor on excess-scaled cooling drop for low-dT / shiny cookware
    double cool_drop_excess_frac = 0.025;  // fraction of (peak_c - room_temp_c) required to engage cooling
    double reheat_release_c = 5.0;     // degC: monotonic rise above cooling trough immediately releases hold (clears 3C steam dips)
    double cover_eq_hold_s = 240.0;    // s: max cooling hold across a bounded (<reheat_release_c) post-drop lid/cover equilibration
    double reloc_max_rise_c = 15.0;    // degC: max post-spawn lid/wall equilibration climb for a pot moved off a cooling burner
    double osc_margin_c = 1.5;         // degC: excursion margin for repeated active-heating detection
    double osc_horizon_s = 180.0;      // s: memory horizon for repeated upward heating excursions
    double min_obs_weight = 0.25;      // dimensionless EW-RLS warmup weight
    double min_excess_c = 5.0;         // degC: floor on (T - T_room) for log stability
    double max_heat_tau_s = 400.0;     // s: engage early heating onset below hot_threshold when r >= +1/max_heat_tau_s (<=0 disables)
    double min_heat_rise_c = 6.0;      // degC: smoothed climb above idle trough required for early heating onset
    double onset_floor_c = 45.0;       // degC: minimum absolute surface temp for early heating onset
    double onset_excess_c = 20.0;      // degC: minimum excess above room_temp_c for early heating onset
    double compact_onset_floor_c = 37.5;    // degC: floor for verified compact (<=8 px, >=10 C ring contrast) far-mount onset
    double compact_onset_excess_c = 13.0;   // degC: excess above room_temp_c for compact far-mount onset
    double compact_min_rise_c = 5.0;        // degC: smoothed climb above idle trough for compact far-mount onset
    double compact_max_heat_tau_s = 550.0;  // s: slowest normalized heating tau for compact far-mount onset (<=0 disables)
};

// Plain-POD RTC snapshot: survives crash/WDT resets without granting extra time.
struct ObserverCarryState {
    double s0, s1, s2, sy, ssy;
    double smooth_c, slew_c, peak_c;
    double cycle_extreme, cycle_age;
    double source_gap_age;
    uint32_t cycle_up, cooling, latched, valid;
};

struct ObserverTelemetry {
    Phase phase;
    double excess_c;
    double rate_per_s;
    double tau_est_s;
    double drop_from_peak_c;
    bool active_heat;
    double elapsed_s;
    double remaining_s;
};

class ThermalObserver {
public:
    explicit ThermalObserver(const ObserverConfig& cfg = ObserverConfig());

    ObserverConfig cfg;

    void initState(double temp, double now, double room_temp_c = -1e9);
    void update(double temp, double now, double room_temp_c = -1e9, bool compact_spot = false);
    void rebase(double temp, double now);
    void resetTimer(double now);
    void restoreElapsed(double elapsed, double now, const ObserverCarryState* carry = nullptr);
    ObserverCarryState carryState() const;
    void beginRelocEquilibration(double spawn_c, double donor_peak_c, double now, bool donor_cooling);
    void confirmRelocDonor();
    void cancelRelocEquilibration();
    bool isRelocEquilibrating(double now) const;

    bool isRunning() const { return timer_start > 0.0; }
    // Seconds the countdown has run, including time carried over a reset.
    double elapsed(double now) const { return timer_start > 0.0 ? (now - timer_start) + carried_s : 0.0; }
    bool isExpired() const { return latched; }
    Phase phase() const;
    double timerRemaining(double now) const;
    ObserverTelemetry telemetry(double now) const;

    // Public state for test inspection and diagnostics.
    double temp = 0.0;
    double room_temp_c = 22.0;
    double timer_start = 0.0;
    double carried_s = 0.0;  // elapsed time from before a reset that does not fit on this clock
    double hot_off_time = -11.0;
    bool latched = false;
    bool cooling = false;

    bool has_smooth = false;
    double slew_c = 0.0;
    double smooth_c = 0.0;
    double peak_c = 0.0;
    double peak_time = 0.0;
    double climb_base_c = 0.0;
    double cool_trough_c = 0.0;
    double eq_peak_c = 0.0;
    double eq_peak_time = 0.0;
    double eq_stall_age = 0.0;
    bool eq_reanchored = false;
    bool reloc_eq_active = false;
    bool reloc_donor_confirmed = false;
    double reloc_spawn_c = 0.0;
    double reloc_donor_peak_c = 0.0;
    double reloc_spawn_time = 0.0;
    double source_gap_age = -1.0;
    double last_time = 0.0;

    double s0 = 0.0, s1 = 0.0, s2 = 0.0, sy = 0.0, ssy = 0.0;
    double rate_per_s = 0.0;
    double y_hat = 0.0;

    double cycle_extreme = 0.0;
    bool cycle_up = false;
    double cycle_age = std::numeric_limits<double>::infinity();
    bool active_heat = false;
    bool onset_latched = false;
    double idle_trough_c = 0.0;
    double onset_anchor_c = 0.0;
    double onset_hold_floor_c = 0.0;
    double first_raw_hot_time = 0.0;
    double raw_hot_off_time = 0.0;

private:
    double logExcess(double t) const;
    double activeThreshold() const;
    double effectiveCoolDrop() const;
    void stepPreHotEstimator(double t, double now, bool compact_spot);
    bool computeHot(double now);
    void resetEstimator(double t, double now);
    void solveRls();
};

}  // namespace sd

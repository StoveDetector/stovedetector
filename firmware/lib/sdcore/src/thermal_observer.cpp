// Pure C++11 implementation of sd::ThermalObserver (O(1), zero heap).
// Pure math, zero heap, verified against Python by esp32/test/thermal_observer/run.py.
#include "thermal_observer.h"

#include <algorithm>
#include <cmath>

namespace sd {

ThermalObserver::ThermalObserver(const ObserverConfig& c)
    : cfg(c), room_temp_c(c.room_temp_c), hot_off_time(-(c.hot_off_delay + 1.0)) {}

double ThermalObserver::logExcess(double t) const {
    return std::log(std::max(cfg.min_excess_c, t - room_temp_c));
}

void ThermalObserver::initState(double t, double now, double room) {
    if (!std::isfinite(t) || !std::isfinite(now)) return;
    if (std::isfinite(room) && room > -1e8) room_temp_c = room;
    temp = t;
    timer_start = 0.0;
    carried_s = 0.0;
    latched = false;
    onset_latched = false;
    onset_hold_floor_c = 0.0;
    idle_trough_c = t;
    onset_anchor_c = t;
    first_raw_hot_time = 0.0;
    raw_hot_off_time = 0.0;
    resetEstimator(t, now);
    if (t >= cfg.hot_threshold) {
        hot_off_time = 0.0;
    } else {
        hot_off_time = -(cfg.hot_off_delay + 1.0);
    }
}

void ThermalObserver::resetEstimator(double t, double now) {
    cooling = false;
    has_smooth = true;
    slew_c = t;
    smooth_c = t;
    peak_c = t;
    peak_time = now;
    climb_base_c = t;
    cool_trough_c = t;
    eq_peak_c = t;
    eq_peak_time = now;
    eq_stall_age = 0.0;
    eq_reanchored = false;
    reloc_eq_active = false;
    reloc_donor_confirmed = false;
    reloc_spawn_c = t;
    reloc_donor_peak_c = 0.0;
    reloc_spawn_time = now;
    source_gap_age = -1.0;
    last_time = now;
    s0 = s1 = s2 = sy = ssy = 0.0;
    rate_per_s = 0.0;
    y_hat = logExcess(t);
    cycle_extreme = t;
    cycle_up = false;
    cycle_age = std::numeric_limits<double>::infinity();
    active_heat = false;
}

double ThermalObserver::effectiveCoolDrop() const {
    if (cfg.cool_drop_excess_frac <= 0.0) return cfg.min_cool_drop_c;
    const double scaled = cfg.cool_drop_excess_frac * std::max(0.0, peak_c - room_temp_c);
    return std::min(cfg.min_cool_drop_c, std::max(cfg.min_cool_drop_floor_c, scaled));
}

double ThermalObserver::activeThreshold() const {
    if (onset_latched && cfg.max_heat_tau_s > 0.0) {
        if (onset_hold_floor_c > 0.0 && cfg.hot_threshold > onset_hold_floor_c) {
            return onset_hold_floor_c;
        }
        if (cfg.hot_threshold > cfg.onset_floor_c) {
            return std::min(cfg.hot_threshold, std::max(cfg.onset_floor_c - 3.0, room_temp_c + cfg.onset_excess_c - 5.0));
        }
    }
    return cfg.hot_threshold;
}

void ThermalObserver::stepPreHotEstimator(double t, double now, bool compact_spot) {
    const bool std_enabled = (cfg.max_heat_tau_s > 0.0 && cfg.hot_threshold > cfg.onset_floor_c + 5.0);
    const bool cmp_enabled = (compact_spot && cfg.max_heat_tau_s > 0.0 &&
                              cfg.compact_max_heat_tau_s > 0.0 &&
                              cfg.hot_threshold > cfg.compact_onset_floor_c + 5.0);
    if (!std_enabled && !cmp_enabled) {
        onset_latched = false;
        onset_hold_floor_c = 0.0;
        return;
    }
    if (!has_smooth) {
        resetEstimator(t, now);
        idle_trough_c = t;
        return;
    }
    const double dt = std::max(0.0, now - last_time);
    last_time = now;
    const double ramp = cfg.slew_limit_c_s * cfg.smooth_tc_s;
    // Sudden upward step (e.g. placing an already-hot mug/dish on a cool stove):
    // rebase to the placed object's temperature so passive cooling never looks like active heating.
    if (dt <= 2.5 && (t - slew_c) > (0.5 * ramp)) {
        resetEstimator(t, now);
        idle_trough_c = t;
        return;
    }
    if (dt > 0.0) {
        const double step_lim = cfg.slew_limit_c_s * dt;
        slew_c = std::min(std::max(t, slew_c - step_lim), slew_c + step_lim);
        const double alpha_s = 1.0 - std::exp(-dt / cfg.smooth_tc_s);
        smooth_c += alpha_s * (slew_c - smooth_c);
        if (smooth_c < idle_trough_c) {
            idle_trough_c = smooth_c;
        }

        const double gamma = std::exp(-dt / cfg.window_s);
        const double s0p = gamma * s0;
        const double s1p = gamma * (s1 - dt * s0);
        const double s2p = gamma * (s2 - 2.0 * dt * s1 + dt * dt * s0);
        const double syp = gamma * sy;
        const double ssyp = gamma * (ssy - dt * sy);

        const double w = 1.0 - gamma;
        const double y = logExcess(smooth_c);
        s0 = s0p + w;
        s1 = s1p;
        s2 = s2p;
        sy = syp + w * y;
        ssy = ssyp;
        solveRls();
    }

    const double floor_c = std::max(cfg.onset_floor_c, room_temp_c + cfg.onset_excess_c);
    if (std_enabled && temp >= floor_c && smooth_c >= floor_c &&
        (smooth_c - idle_trough_c) >= cfg.min_heat_rise_c &&
        s0 >= cfg.min_obs_weight &&
        rate_per_s >= (1.0 / cfg.max_heat_tau_s)) {
        onset_latched = true;
        onset_hold_floor_c = std::min(cfg.hot_threshold,
                                      std::max(cfg.onset_floor_c - 3.0, room_temp_c + cfg.onset_excess_c - 5.0));
    } else if (cmp_enabled) {
        const double cmp_floor_c = std::max(cfg.compact_onset_floor_c, room_temp_c + cfg.compact_onset_excess_c);
        if (temp >= cmp_floor_c && smooth_c >= cmp_floor_c &&
            (smooth_c - idle_trough_c) >= cfg.compact_min_rise_c &&
            s0 >= cfg.min_obs_weight &&
            rate_per_s >= (1.0 / cfg.compact_max_heat_tau_s)) {
            onset_latched = true;
            onset_hold_floor_c = std::min(cfg.hot_threshold,
                                          std::max(cfg.compact_onset_floor_c - 3.0,
                                                   room_temp_c + cfg.compact_onset_excess_c - 3.0));
        }
    }
}

bool ThermalObserver::computeHot(double now) {
    if (temp >= activeThreshold()) {
        hot_off_time = 0.0;
        return true;
    }
    if (hot_off_time == 0.0) {
        hot_off_time = now;
    }
    return (now - hot_off_time) < cfg.hot_off_delay;
}

void ThermalObserver::rebase(double t, double now) {
    if (!std::isfinite(t) || !std::isfinite(now)) return;
    temp = t;
    onset_latched = false;
    onset_hold_floor_c = 0.0;
    idle_trough_c = t;
    onset_anchor_c = t;
    first_raw_hot_time = (t >= cfg.hot_threshold) ? now : 0.0;
    raw_hot_off_time = 0.0;
    resetEstimator(t, now);
}

void ThermalObserver::resetTimer(double now) {
    timer_start = now;
    carried_s = 0.0;
    latched = false;
    if (first_raw_hot_time > 0.0 && first_raw_hot_time < now) {
        first_raw_hot_time = now;
    }
}

void ThermalObserver::restoreElapsed(double elapsed, double now, const ObserverCarryState* carry) {
    if (!std::isfinite(elapsed) || !std::isfinite(now)) return;
    // The caller's clock may have started again from zero (a crash or watchdog
    // reset: seconds since boot). timer_start must stay positive, because
    // positive is what "running" means, so the part of the elapsed time that
    // does not fit before `now` on this clock is kept in carried_s.
    const double e = std::max(0.0, elapsed);
    timer_start = std::max(1e-3, now - e);
    carried_s = e - (now - timer_start);
    latched = false;
    const bool carry_ok = carry && carry->valid &&
        std::isfinite(carry->s0) && carry->s0 >= 0.0 &&
        std::isfinite(carry->s1) &&
        std::isfinite(carry->s2) && carry->s2 >= 0.0 &&
        std::isfinite(carry->sy) && std::isfinite(carry->ssy) &&
        std::isfinite(carry->smooth_c) && std::isfinite(carry->slew_c) &&
        std::isfinite(carry->peak_c) && std::isfinite(carry->cycle_extreme) &&
        std::isfinite(carry->source_gap_age);
    if (carry_ok) {
        s0 = carry->s0;
        s1 = carry->s1;
        s2 = carry->s2;
        sy = carry->sy;
        ssy = carry->ssy;
        smooth_c = carry->smooth_c;
        slew_c = carry->slew_c;
        peak_c = carry->peak_c;
        peak_time = now;
        climb_base_c = carry->smooth_c;
        cool_trough_c = carry->smooth_c;
        eq_peak_c = carry->smooth_c;
        eq_peak_time = now;
        eq_stall_age = 0.0;
        eq_reanchored = false;
        reloc_eq_active = false;
        reloc_donor_confirmed = false;
        has_smooth = true;
        cycle_extreme = carry->cycle_extreme;
        cycle_age = carry->cycle_age;
        cycle_up = carry->cycle_up != 0;
        source_gap_age = carry->source_gap_age;
        last_time = now;
        latched = carry->latched != 0;
        cooling = latched ? false : (carry->cooling != 0);
        solveRls();
    } else {
        cooling = false;
        if (elapsed >= cfg.duration) latched = true;
    }
}

ObserverCarryState ThermalObserver::carryState() const {
    ObserverCarryState c{};
    c.s0 = s0;
    c.s1 = s1;
    c.s2 = s2;
    c.sy = sy;
    c.ssy = ssy;
    c.smooth_c = smooth_c;
    c.slew_c = slew_c;
    c.peak_c = peak_c;
    c.cycle_extreme = cycle_extreme;
    c.cycle_age = cycle_age;
    c.source_gap_age = source_gap_age;
    c.cycle_up = cycle_up ? 1u : 0u;
    c.cooling = cooling ? 1u : 0u;
    c.latched = latched ? 1u : 0u;
    c.valid = (isRunning() && has_smooth) ? 1u : 0u;
    return c;
}

void ThermalObserver::beginRelocEquilibration(double spawn_c, double donor_peak_c, double now, bool donor_cooling) {
    if (cfg.cover_eq_hold_s <= 0.0 || !std::isfinite(spawn_c) || !std::isfinite(donor_peak_c) ||
        donor_peak_c < spawn_c + 15.0) {
        return;
    }
    reloc_eq_active = true;
    reloc_donor_confirmed = donor_cooling;
    reloc_spawn_c = spawn_c;
    reloc_donor_peak_c = donor_peak_c;
    reloc_spawn_time = now;
}

void ThermalObserver::confirmRelocDonor() {
    if (reloc_eq_active) reloc_donor_confirmed = true;
}

void ThermalObserver::cancelRelocEquilibration() {
    reloc_eq_active = false;
    reloc_donor_confirmed = false;
}

bool ThermalObserver::isRelocEquilibrating(double now) const {
    if (!reloc_eq_active || cooling || latched || active_heat) return false;
    const double max_window = cfg.duration + cfg.cover_eq_hold_s;
    return (now - reloc_spawn_time) < max_window && elapsed(now) < max_window;
}

void ThermalObserver::solveRls() {
    const double det = s0 * s2 - s1 * s1;
    if (s0 >= cfg.min_obs_weight && det > 1e-9) {
        rate_per_s = (s0 * ssy - s1 * sy) / det;
        y_hat = (s2 * sy - s1 * ssy) / det;
    } else {
        rate_per_s = 0.0;
        y_hat = logExcess(smooth_c);
    }
}

void ThermalObserver::update(double t, double now, double room, bool compact_spot) {
    if (!std::isfinite(t) || !std::isfinite(now)) return;
    if (std::isfinite(room) && room > -1e8) {
        if (timer_start == 0.0 || !has_smooth) {
            room_temp_c = room;
        } else {
            const double dt_r = std::max(0.0, now - last_time);
            if (dt_r > 0.0) {
                // Reject fast stove-plume glare shifts in frameMedian during an active
                // episode so disappearing burner halo never makes a slow-cooling pot look
                // like its excess (T - T_room) is rising, and rising stove glare never
                // makes a steady burner look like its excess is falling.
                const double room_tc = (room < room_temp_c) ? 1800.0 : 600.0;
                room_temp_c += (1.0 - std::exp(-dt_r / room_tc)) * (room - room_temp_c);
            }
        }
    }
    temp = t;
    if (t >= cfg.hot_threshold) {
        if (first_raw_hot_time <= 0.0) first_raw_hot_time = now;
        raw_hot_off_time = 0.0;
    } else if (first_raw_hot_time > 0.0) {
        if (raw_hot_off_time == 0.0) raw_hot_off_time = now;
        if ((now - raw_hot_off_time) >= cfg.hot_off_delay) {
            first_raw_hot_time = 0.0;
            raw_hot_off_time = 0.0;
        }
    }
    bool stepped_prehot = false;
    if (timer_start == 0.0 && t < cfg.hot_threshold) {
        stepPreHotEstimator(t, now, compact_spot);
        stepped_prehot = true;
    }
    const bool is_hot = computeHot(now);

    if (is_hot && timer_start == 0.0) {
        timer_start = now;
        carried_s = 0.0;
        latched = false;
        if (onset_latched) {
            cooling = false;
            onset_anchor_c = smooth_c;
            peak_c = smooth_c;
            peak_time = now;
            climb_base_c = idle_trough_c;
            cool_trough_c = smooth_c;
            eq_peak_c = smooth_c;
            eq_peak_time = now;
            eq_stall_age = 0.0;
            eq_reanchored = false;
            cycle_extreme = smooth_c;
            cycle_up = false;
            cycle_age = std::numeric_limits<double>::infinity();
            active_heat = false;
        } else {
            resetEstimator(t, now);
        }
    } else if (!is_hot) {
        if (timer_start > 0.0) {
            resetEstimator(t, now);
            idle_trough_c = t;
            onset_anchor_c = t;
        }
        timer_start = 0.0;
        carried_s = 0.0;
        latched = false;
        cooling = false;
        onset_latched = false;
        onset_hold_floor_c = 0.0;
        first_raw_hot_time = 0.0;
        raw_hot_off_time = 0.0;
        return;
    }

    if (t < activeThreshold()) {
        const bool reloc_holding = isRelocEquilibrating(now) && reloc_donor_confirmed;
        if (timer_start > 0.0 && !cooling && !reloc_holding && elapsed(now) >= cfg.duration) {
            latched = true;
        }
        return;
    }

    if (stepped_prehot) {
        // Estimator already stepped at `now` when onset_latched just engaged.
        if (timer_start > 0.0 && !cooling && elapsed(now) >= cfg.duration) {
            latched = true;
        }
        return;
    }

    const double dt = std::max(0.0, now - last_time);
    last_time = now;
    cycle_age += dt;

    // Stage 1: slew limit + EMA + sustained source-step rebase
    if (!has_smooth) {
        has_smooth = true;
        slew_c = t;
        smooth_c = t;
        peak_c = t;
        peak_time = now;
        climb_base_c = t;
        cool_trough_c = t;
        eq_peak_c = t;
        eq_peak_time = now;
        eq_stall_age = 0.0;
        eq_reanchored = false;
    } else if (dt > 0.0) {
        const double step_lim = cfg.slew_limit_c_s * dt;
        slew_c = std::min(std::max(t, slew_c - step_lim), slew_c + step_lim);
        const double alpha_s = 1.0 - std::exp(-dt / cfg.smooth_tc_s);
        smooth_c += alpha_s * (slew_c - smooth_c);
    }

    const double ramp = cfg.slew_limit_c_s * cfg.smooth_tc_s;
    if (slew_c - t > ramp) {
        source_gap_age = source_gap_age >= 0.0 ? source_gap_age + dt : 0.0;
    } else {
        source_gap_age = -1.0;
    }
    if (source_gap_age >= cfg.smooth_tc_s && (smooth_c - slew_c) >= ramp * (1.0 - std::exp(-1.0))) {
        rebase(t, now);
        if (elapsed(now) >= cfg.duration) latched = true;
        return;
    }

    const double smooth = smooth_c;
    if (smooth > peak_c) {
        peak_c = smooth;
        peak_time = now;
    }
    if (!cooling && smooth < climb_base_c) climb_base_c = smooth;
    if (onset_latched) {
        if (smooth >= cfg.hot_threshold) {
            // Graduated from early pre-65C heating onset into the primary hot_threshold band:
            // keep Watching continuous and anchor the standard deadline at the raw 65C crossing.
            onset_latched = false;
            onset_hold_floor_c = 0.0;
            if (carried_s == 0.0 && !latched) {
                timer_start = (first_raw_hot_time > 0.0) ? first_raw_hot_time : now;
            }
        } else if ((smooth - onset_anchor_c) >= 2.0) {
            // Still actively climbing through the 45..65C preheat band (at most 10 bounded
            // +2C steps before reaching 65C): defer alarm expiry until plateau or >=65C.
            onset_anchor_c = smooth;
            if (carried_s == 0.0 && !latched) {
                timer_start = now;
            }
        }
    }

    // Stage 2: shift-invariant EW-RLS on y = ln(T_smooth - T_room)
    if (dt > 0.0) {
        const double gamma = std::exp(-dt / cfg.window_s);
        const double s0p = gamma * s0;
        const double s1p = gamma * (s1 - dt * s0);
        const double s2p = gamma * (s2 - 2.0 * dt * s1 + dt * dt * s0);
        const double syp = gamma * sy;
        const double ssyp = gamma * (ssy - dt * sy);

        const double w = 1.0 - gamma;
        const double y = logExcess(smooth);
        s0 = s0p + w;
        s1 = s1p;
        s2 = s2p;
        sy = syp + w * y;
        ssy = ssyp;
        solveRls();
    }

    // Stage 3: repeated active-heating oscillation detector
    bool repeated_heat = false;
    if (cycle_up) {
        cycle_extreme = std::max(cycle_extreme, smooth);
        if (cycle_extreme - smooth >= cfg.osc_margin_c) {
            cycle_up = false;
            cycle_extreme = smooth;
        }
    } else {
        cycle_extreme = std::min(cycle_extreme, smooth);
        if (smooth - cycle_extreme >= cfg.osc_margin_c) {
            repeated_heat = cycle_age <= cfg.osc_horizon_s;
            cycle_age = 0.0;
            cycle_up = true;
            cycle_extreme = smooth;
        }
    }

    if (repeated_heat) {
        active_heat = true;
        cooling = false;
        peak_c = smooth;
        peak_time = now;
        climb_base_c = smooth;
        s0 = s1 = s2 = sy = ssy = 0.0;
        rate_per_s = 0.0;
    } else if (active_heat &&
               (cycle_age > cfg.osc_horizon_s ||
                (!cycle_up && cycle_age >= cfg.window_s &&
                 (peak_c - smooth) >= 10.0 && rate_per_s <= (-1.0 / cfg.max_cool_tau_s)))) {
        active_heat = false;
    }

    if (latched) {
        cooling = false;
        return;
    }

    const double eff_cool_drop = effectiveCoolDrop();
    // One-shot peak-turnaround re-anchor: once smooth has stayed below peak_c for
    // 5 * smooth_tc_s (30 s; plus 21.6 s EW-RLS warmup = 51.6 s > 45 s, clearing the
    // full off-stroke of 48..90 s electric-coil cycles) after a genuine climb
    // (>= max(2.0 C, osc_margin_c), covering both heating ramps and post-rebase lid
    // equilibration), drop residual pre-peak positive momentum if rate_per_s > 0.
    const double turnaround_min_climb = std::max(2.0, cfg.osc_margin_c);
    if (!cooling && !active_heat && !onset_latched &&
        (now - peak_time) >= (5.0 * cfg.smooth_tc_s) &&
        (peak_c - climb_base_c) >= turnaround_min_climb &&
        (peak_c - smooth) >= (0.2 * eff_cool_drop) &&
        rate_per_s > 0.0) {
        s0 = s1 = s2 = sy = ssy = 0.0;
        rate_per_s = 0.0;
        y_hat = logExcess(smooth);
        climb_base_c = smooth;
    }

    const double engage_rate = -1.0 / cfg.max_cool_tau_s;
    const double release_rate = -1.0 / cfg.release_cool_tau_s;
    const bool reloc_rollover_drop = reloc_eq_active && reloc_donor_confirmed &&
                                     (now - peak_time) >= (5.0 * cfg.smooth_tc_s) &&
                                     (peak_c - smooth) >= (0.6 * eff_cool_drop);
    const bool dropped_enough = ((peak_c - smooth) >= eff_cool_drop) || reloc_rollover_drop;

    if (active_heat) {
        cooling = false;
        eq_stall_age = 0.0;
        eq_reanchored = false;
        cancelRelocEquilibration();
    } else if (!cooling) {
        if (reloc_eq_active) {
            const double max_window = cfg.duration + cfg.cover_eq_hold_s;
            if ((smooth - reloc_spawn_c) > cfg.reloc_max_rise_c ||
                smooth > (reloc_donor_peak_c - 10.0) ||
                (now - reloc_spawn_time) >= max_window ||
                elapsed(now) >= max_window ||
                ((now - reloc_spawn_time) >= 60.0 && !reloc_donor_confirmed)) {
                cancelRelocEquilibration();
            }
        }
        if (dropped_enough && rate_per_s <= engage_rate) {
            cooling = true;
            cool_trough_c = smooth;
            eq_peak_c = smooth;
            eq_peak_time = now;
            eq_stall_age = 0.0;
            eq_reanchored = false;
            cancelRelocEquilibration();
        }
    } else {
        if (smooth < cool_trough_c) {
            cool_trough_c = smooth;
            eq_peak_c = smooth;
            eq_peak_time = now;
            eq_reanchored = false;
        } else if (smooth > eq_peak_c) {
            eq_peak_c = smooth;
            eq_peak_time = now;
        }
        const bool reheated = cfg.reheat_release_c > 0.0 && (smooth - cool_trough_c) >= cfg.reheat_release_c;
        // Post-equilibration crest rollover: when a cooler lid placed onto hotter
        // turned-off food warms slightly (< reheat_release_c) to equilibrate and then
        // turns downward for 5 * smooth_tc_s (30 s), re-anchor EW-RLS once so the
        // post-equilibration cooling slope converges within the hold window.
        if (!reheated && !eq_reanchored &&
            (eq_peak_c - cool_trough_c) >= 1.0 &&
            (now - eq_peak_time) >= (5.0 * cfg.smooth_tc_s) &&
            (eq_peak_c - smooth) >= (0.2 * eff_cool_drop) &&
            rate_per_s > release_rate) {
            s0 = s1 = s2 = sy = ssy = 0.0;
            rate_per_s = 0.0;
            y_hat = logExcess(smooth);
            eq_reanchored = true;
        }
        // Bounded passive cover-equilibration hold: only when smooth is still at least
        // reheat_release_c (5 C) below peak_c and experienced a real [1.0 C, 5 C)
        // post-trough bounce (above sensor noise on monotonic turned-down plateaus).
        const bool cover_eq_candidate = !reheated && !active_heat &&
                                        cfg.cover_eq_hold_s > 0.0 &&
                                        (peak_c - smooth) >= cfg.reheat_release_c &&
                                        (eq_peak_c - cool_trough_c) >= 1.0;
        if (rate_per_s <= engage_rate) {
            eq_stall_age = 0.0;
        } else if (rate_per_s >= release_rate && cover_eq_candidate) {
            eq_stall_age += dt;
        }
        const bool stall_released = (rate_per_s >= release_rate) &&
                                    (!cover_eq_candidate || eq_stall_age >= cfg.cover_eq_hold_s);
        if (reheated || stall_released || (peak_c - smooth) < (eff_cool_drop * 0.5)) {
            cooling = false;
            eq_stall_age = 0.0;
            eq_reanchored = false;
            peak_c = smooth;
            peak_time = now;
            climb_base_c = smooth;
            if (reheated) {
                s0 = s1 = s2 = sy = ssy = 0.0;
                rate_per_s = 0.0;
            }
        }
    }

    const bool actively_climbing = (cfg.max_heat_tau_s > 0.0) &&
                                   (s0 >= cfg.min_obs_weight) &&
                                   (rate_per_s >= (1.0 / cfg.max_heat_tau_s));
    if (reloc_eq_active && elapsed(now) >= cfg.duration && (!reloc_donor_confirmed || actively_climbing)) {
        cancelRelocEquilibration();
    }
    const bool reloc_holding = isRelocEquilibrating(now) && reloc_donor_confirmed && !actively_climbing;
    if (timer_start > 0.0 && !cooling && !reloc_holding && elapsed(now) >= cfg.duration) {
        latched = true;
    }
}

Phase ThermalObserver::phase() const {
    if (timer_start <= 0.0) return Phase::Idle;
    if (latched) return Phase::Alarm;
    if (cooling) return Phase::Cooling;
    return Phase::Watching;
}

double ThermalObserver::timerRemaining(double now) const {
    if (timer_start <= 0.0) return -1.0;
    return std::max(0.0, cfg.duration - elapsed(now));
}

ObserverTelemetry ThermalObserver::telemetry(double now) const {
    ObserverTelemetry t{};
    t.phase = phase();
    t.excess_c = smooth_c - room_temp_c;
    t.rate_per_s = rate_per_s;
    t.tau_est_s = (rate_per_s < -1e-7) ? (-1.0 / rate_per_s) : std::numeric_limits<double>::infinity();
    t.drop_from_peak_c = std::max(0.0, peak_c - smooth_c);
    t.active_heat = active_heat;
    t.elapsed_s = elapsed(now);
    t.remaining_s = timerRemaining(now);
    return t;
}

}  // namespace sd

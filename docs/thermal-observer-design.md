# ThermalObserver — Control-Systems Redesign of the Stove Safety Timer

A physically grounded, O(1), allocation-free stove safety timer implemented in pure C++11 ([thermal_observer.h](../firmware/lib/sdcore/src/thermal_observer.h) and [thermal_observer.cpp](../firmware/lib/sdcore/src/thermal_observer.cpp)) as a single source of truth — no duplicate Python implementation.

## Why redesign?

`BucketTimer` accumulated two coupled cooling detectors (a `5%` bucket crossing + EMA trough baseline that resets `elapsed`, plus a `1.5 °C` peak-hold cooling gate that pauses expiry) totaling ~20 interacting state variables.

A control-systems approach starts from the plant ODE instead:

```text
dT/dt = u(t) - (T - T_room) / tau
```

Transforming to **log excess temperature** `y(t) = ln(max(T - T_room, 5 °C))`:

```text
dy/dt = u(t) / (T - T_room) - 1 / tau
```

- **Passive cooling (`u = 0`):** a straight line of constant negative fractional slope `-1 / tau`, independent of absolute temperature (works identically at `240 °C` and `35 °C`).
- **Active steady heat (`u > 0`):** flat (`dy/dt ~ 0`).
- **Electric coil cycling:** periodic upward energy injections with mean `dy/dt ~ 0` over the fading-memory window.

## State Machine

```mermaid
stateDiagram-v2
  [*] --> Idle
  Idle --> Watching: "T >= hot_threshold"
  Watching --> Idle: "T < hot_threshold for hot_off_delay (10 s)"
  Watching --> Watching: "human motion (reset countdown)"
  Watching --> Cooling: "elapsed >= duration & passive cooling (rate <= -1/12000 & drop >= eff_cool_drop & !active_heat)"
  Watching --> Alarm: "elapsed >= duration & (not cooling or active_heat)"
  Cooling --> Idle: "T < hot_threshold for 10 s"
  Cooling --> Watching: "human motion (reset countdown)"
  Cooling --> Alarm: "cooling stalls (rate >= -1/16000) or active_heat oscillation"
  Alarm --> Idle: "T < hot_threshold for 10 s"
  Alarm --> Watching: "human motion (reset countdown)"
```

## 3-Stage Architecture

1. **Signal conditioning & source-step gate:**
   - Readings below `hot_threshold` feed only `hot_off_delay` (brief 2 s hand/lid covers are invisible).
   - `2 °C/s` slew limiter + `6 s` EMA rejects single-frame sensor spikes.
   - Sustained downward discontinuity (`> 12 °C` for `6 s`, e.g., a pan covering an exposed coil) triggers `rebase()`, resetting the estimator to the new surface while keeping `elapsed` and any latched alarm.
2. **Shift-invariant Exponentially Weighted Recursive Least Squares (EW-RLS):**
   - Tracks 5 centered sufficient statistics (`s0, s1, s2, sy, ssy`) relative to `now` over a fading-memory horizon `W = 75 s`.
   - Zero heap, O(1) per sample, 100% frame-rate invariant (`dt = 0.125..2.0 s`), zero floating-point epoch cancellation.
   - Directly estimates `rate_per_s = dy/dt` and `tau_est_s = -1 / rate_per_s`.
3. **Active-heat oscillation guard & single safety clock:**
   - Two filtered upward excursions `>= 1.5 °C` separated by a `>= 1.5 °C` fall within `180 s` flag `active_heat = true`, releasing any cooling hold immediately (catches coil cycling and periodic reheating while ignoring a single `3 °C / 15 s` negative dip).
   - One countdown clock (`timer_start`), reset only by human motion or going cold. Cooling gates expiry (`rate_per_s <= -1/12000`, release `>= -1/16000`, excess-scaled drop `clamp(0.025 * (peak_c - T_room), 0.85 °C, 1.50 °C)`, 30 s post-peak EW-RLS turnaround re-anchor, bounded `240 s` cover-equilibration hold across `[1.0 °C, 5.0 °C)` post-drop lid bounces, donor-seeded cross-burner relocated-pot equilibration window, and active-episode ambient glare stabilization) and never resets `elapsed`.

## Debuggable Telemetry

Every frame exposes 4 human-readable physical numbers via `telemetry(now)`:

| Field | Meaning |
|---|---|
| `excess_c` | Smoothed degrees above `T_room` |
| `tau_est_s` | Estimated Newton cooling time constant (`-1 / rate_per_s`, or `inf` when flat/heating) |
| `active_heat` | Whether repeated upward energy injection was detected within `180 s` |
| `elapsed_s` / `remaining_s` | Unattended countdown state (`idle` / `watching` / `cooling` / `alarm`) |

## Head-to-Head Benchmark vs `BucketTimer`

Run `python3 firmware/test/run.py` to compile `firmware/lib/sdcore/src/*.cpp` natively (`-Wall -Wextra -Werror`) and run all unit, kitchen, and Monte Carlo checks directly against the C++ implementation:

| Scenario | `BucketTimer` | `ThermalObserver` |
|---|---|---|
| **20 R3 cooling-to-cold traces (`tau = 300..8000 s`, clean + OU noise + `3 °C / 15 s` dip)** | 0/20 false alarms (21 flips/trace) | **0/20 false alarms (1 flip/trace)** |
| **50-seed Monte Carlo OU noise at `tau = 8000 s`** | — | **0/50 false alarms** |
| **Paired counterexample (`tau = 3000 s` + repeated `3.5 °C` reheating)** | Alarms at `940.5 s` (27 flips) | **Alarms at `899.8 s` (0 flips)** |
| **Electric coil cycling (`48 s / 60 s / 90 s` periods)** | Alarms at `344–372 s` (7–13 flips) | **Alarms at exact `300.0 s` (0–2 flips)** |
| **Burner turned down, not off (`165 → 90 °C`, `tau = 60 / 150 / 400 s`)** | `618 / 1023 / 1630 s` | **`613 / 919 / 1675 s`** |
| **1-hour steady simmer wobble (`±1.3 °C`)** | **205 status flips** | **4 status flips (51× less chatter)** |
| **Pan covering exposed coil (`160 → 100 °C`) + mid-cook reboot** | Alarms at `300.0 s` | **Alarms at `300.0 s` (0 flips)** |
| **Brief 2 s lid cover (`< hot_threshold`)** | Alarms at `300.0 s` | **Alarms at `300.0 s` (0 flips)** |
| **Induction kettle (`hot = 29 °C`) ON / OFF** | `300.0 s` / quiet | **`300.0 s` / quiet** |
| **276-scenario full cooktop suite (gas/propane/coil/smooth/induction, 2.44M frames)** | `254 / 276` pass (false-alarms on 10 L slow-cooling pot `off_cooling_bigpot`) | **`261 / 276` pass (0 human-attendance regressions; fixes `off_cooling_bigpot` + all 7/7 `F2` steam/plume confounds)** |

## 2-Tap Nyquist Motion Notch (`ThermalMotionDetector`)

The MLX90640 reads alternating chessboard sub-pages on successive frames. Any small per-sub-page offset mismatch produces a spectral peak right at the Nyquist frequency ($f_s / 2 = 2\text{ Hz}$ at $4\text{ Hz}$ frame rate), inflating frame-to-frame pixel deltas $|\Delta T|$ and causing noise-only false presence resets.

Before computing frame-to-frame motion deltas, `sd::ThermalMotionDetector` applies a zero-heap 2-tap FIR notch:

```text
smooth[n] = 0.5 * (frame[n] + frame[n - 1])
```

- **Exact spectral zero at $f_s / 2$** (`|H(f_s/2)| = 0`): completely cancels alternating sub-page checkerboard offset.
- **~50% reduction in cold-pixel $|\Delta T|$ RMS** and 2–3× fewer false `>= 2.5 °C` transient pixel hits.
- **Slow human motion untouched:** at $0.2\text{–}0.4\text{ Hz}$ (a person walking or stirring), $|H(f)| = \cos(\pi f / f_s) \ge 0.95$.

## Per-Pixel High-Frequency Flutter Gate (`ThermalMotionDetector`)

Boiling steam, range-hood drafts, and hot-air appliance vents still carry turbulent energy in the $0.3\text{–}1.5\text{ Hz}$ band below the Nyquist notch. Because a turbulent plume flickers back and forth around a mean temperature while a person entering or leaving a pixel produces a monotonic edge ($< 0.25\text{ Hz}$), `sd::ThermalMotionDetector` tracks a per-pixel EMA ($\tau \approx 15\text{ s}$) of back-to-back sign-reversal magnitude:

```text
rev[i]     = (delta[i] * prev_delta[i] < 0) ? min(|delta[i]|, |prev_delta[i]|) : 0
flutter[i] = (1 - alpha) * flutter[i] + alpha * rev[i]    // alpha = 1/60 at 4 Hz
```

Any pixel whose `flutter[i] >= 0.16 °C` is excluded from the motion-centroid candidates on valid frames (corrupted frames with `> max_pixels` transients do not update `flutter`):

- **Monotonic human entry/exit edges produce `rev == 0`**, so human motion passes cleanly even alongside a boiling pot.
- **Persistent turbulent plumes (`steam_op0.15/0.3/0.6`, `hood_fan`, `airfryer`, `oven_vent`)** saturate `flutter[i]` within seconds and drop to zero false resets — clearing **7 / 7 `F2` scenarios** in the 276-scenario cooktop benchmark (`295–307 s` alarm latency) with **zero human-attendance regressions** and **91 / 91** 3D multi-angle simulations passing.

## Integration

`sd::ThermalObserver` is the sole safety timer in `firmware/src/safety.cpp`, running on Core 1 at 4 Hz with `RTC_NOINIT_ATTR` carry preservation across watchdog/crash reboots and live telemetry exposed on the local web UI (`/api/status`).

#!/usr/bin/env python3
"""Native C++11 verification suite for StoveDetector sdcore.

Compiles firmware/lib/sdcore/src/*.cpp natively with g++ (-Wall -Wextra -Werror)
and verifies:
  - sdcore unit suite (sanitizeFrame, MaskGuard, AlarmInput, HandCover,
    ThermalMotionDetector, FlaggedPixels)
  - ThermalObserver across all 20 R3 cooling-to-cold traces (0 false alarms)
  - Paired counterexample: slow cooling + repeated 3.5 C reheating pulses
  - Electric coil cycling (48 s, 60 s, 90 s periods)
  - Burner turned down to low (165 C -> 110 / 98 / 90 C)
  - Pan covering exposed coil + mid-cook crash/WDT reboot with RTC carry
  - Brief 2 s lid cover (< hot_threshold)
  - Low-threshold induction kettle (hot = 29 C)
  - Frame-rate invariance (1 Hz vs 4 Hz) & telemetry()
  - Big pot slow cooling after electric coil cycling (0 false alarms)
  - High-noise (1.5 C Gaussian) steady burner deadline bound
  - 50-seed Monte Carlo noise robustness at tau = 8000 s (in compiled C++)
  - 3D multi-angle thermal stove & MLX90640 camera simulation suite (7 mounts x 10 scenarios)
"""

import csv
import math
import random
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
SDCORE = HERE.parent / "lib" / "sdcore" / "src"
SIMDIR = HERE / "sim"
sys.path.insert(0, str(HERE))

from cooling_traces import cooling_trace  # noqa: E402


def compile_sim(tmp: Path, asan: bool = False) -> Path:
    sim_exe = tmp / "sim_suite"
    common = ["g++", "-std=c++17", "-O2", "-pthread", "-Wall", "-Wextra", "-Werror", f"-I{SDCORE}", f"-I{SIMDIR}"]
    if asan:
        common += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
    subprocess.run(
        common
        + [
            str(SIMDIR / "sim_suite.cpp"),
            str(SIMDIR / "thermal_sim.cpp"),
            str(SDCORE / "thermal_observer.cpp"),
            str(SDCORE / "frame.cpp"),
            str(SDCORE / "flagged_pixels.cpp"),
            str(SDCORE / "thermal_motion.cpp"),
            str(SDCORE / "hand_cover.cpp"),
            "-o",
            str(sim_exe),
        ],
        check=True,
    )
    return sim_exe


def compile_binaries(tmp: Path, asan: bool = False, include_sim: bool = True) -> tuple[Path, Path, Path | None]:
    obs_exe = tmp / "observer_cli"
    unit_exe = tmp / "sdcore_unit"
    common = ["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{SDCORE}"]
    if asan:
        common += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
    subprocess.run(
        common + [str(HERE / "observer_cli.cpp"), str(SDCORE / "thermal_observer.cpp"), "-o", str(obs_exe)],
        check=True,
    )
    subprocess.run(
        common
        + [
            str(HERE / "sdcore_unit.cpp"),
            str(SDCORE / "thermal_observer.cpp"),
            str(SDCORE / "frame.cpp"),
            str(SDCORE / "flagged_pixels.cpp"),
            str(SDCORE / "thermal_motion.cpp"),
            str(SDCORE / "hand_cover.cpp"),
            "-o",
            str(unit_exe),
        ],
        check=True,
    )
    sim_exe = compile_sim(tmp, asan=asan) if include_sim else None
    return obs_exe, unit_exe, sim_exe


def run_cpp(exe: Path, cmds: list[str], hot: float = 80.0, dur: float = 300.0):
    full_cmds = [f"cfg {hot} {dur}"] + cmds
    res = subprocess.run([str(exe)], input="\n".join(full_cmds) + "\n", text=True, capture_output=True, check=True)
    lines = [ln.strip() for ln in res.stdout.splitlines() if ln.strip()]

    alarm_step = None
    flips = 0
    prev_p = None
    telem = []
    step_idx = 0
    for ln in lines:
        parts = ln.split()
        if parts[0] == "telem":
            telem.append(
                {
                    "phase": parts[1],
                    "excess_c": float(parts[2]),
                    "tau_est_s": math.inf if float(parts[3]) < 0 else float(parts[3]),
                    "active_heat": bool(int(parts[4])),
                    "elapsed_s": float(parts[5]),
                    "remaining_s": float(parts[6]),
                }
            )
            continue
        p = parts[0]
        if prev_p is not None and p != prev_p and {p, prev_p} == {"watching", "cooling"}:
            flips += 1
        prev_p = p
        if p == "alarm" and alarm_step is None:
            alarm_step = step_idx
        step_idx += 1
    return alarm_step, flips, telem


def main():
    argv = sys.argv[1:]
    sim_extra: list[str] = []
    if "--" in argv:
        sep = argv.index("--")
        sim_extra = argv[sep + 1 :]
        argv = argv[:sep]

    asan = "--asan" in argv
    sim_only = "--sim-only" in argv
    no_sim = "--no-sim" in argv
    sim_verbose = "--sim-verbose" in argv

    with tempfile.TemporaryDirectory() as td:
        if sim_only:
            sim_exe = compile_sim(Path(td), asan=asan)
            subprocess.run([str(sim_exe)] + sim_extra, check=True)
            return

        exe, unit_exe, sim_exe = compile_binaries(Path(td), asan=asan, include_sim=not no_sim)
        subprocess.run([str(unit_exe), str(HERE / "recordings" / "frames")], check=True)

        # 1. All 20 R3 cooling-to-cold traces
        for tau in (300, 600, 1200, 1500, 2400, 3000, 3600, 5400, 7200, 8000):
            for noise in (False, True):
                cmds = []
                first = True
                for now, temp, present in cooling_trace(float(tau), dip=3.0, width=15.0, noise=noise):
                    if first:
                        cmds.append(f"init {temp:.6f} {now:.6f}")
                        first = False
                    cmds.append(f"upd {temp:.6f} {now:.6f}")
                    if present:
                        cmds.append(f"reset {now:.6f}")
                alarm, flips, _ = run_cpp(exe, cmds)
                assert alarm is None, f"R3 false alarm on tau={tau} noise={noise} at step {alarm}"
                assert flips <= 2, f"Too many flips ({flips}) on tau={tau} noise={noise}"
        print("PASS 20/20 R3 cooling-to-cold traces (0 false alarms)")

        # 2. Paired counterexample: slow cooling + repeated 3.5 C reheating pulses
        cmds = []
        first = True
        for now, temp, present in cooling_trace(3000.0, dip=0.0, noise=True, end=1800):
            s = now - 1000.0
            if s > 650 and (s - 650) % 70 < 20:
                temp += 3.5 * math.sin(math.pi * ((s - 650) % 70) / 20.0)
            if first:
                cmds.append(f"init {temp:.6f} {now:.6f}")
                first = False
            cmds.append(f"upd {temp:.6f} {now:.6f}")
            if present:
                cmds.append(f"reset {now:.6f}")
        alarm, _, _ = run_cpp(exe, cmds)
        assert alarm is not None
        print(f"PASS paired reheating counterexample alarmed at {alarm * 0.25:.1f}s")

        # 3. Electric coil cycling (48s, 60s, 90s)
        for period in (48, 60, 90):
            cmds = ["init 175.0 1000.0"]
            for k in range(500 * 4):
                s = k * 0.25
                temp = 175.0 + 35.0 * (0.5 - 0.5 * math.cos(2 * math.pi * (s % period) / period))
                cmds.append(f"upd {temp:.6f} {1000.0 + s:.6f}")
            cmds.append("telem 1500.0")
            alarm, _, telem = run_cpp(exe, cmds)
            assert alarm is not None and 299.0 <= alarm * 0.25 <= 305.0
            assert telem[-1]["active_heat"] is True
        print("PASS electric coil cycling (48s/60s/90s) alarmed on deadline (300s)")

        # 4. Burner turned down to low (165 C -> 110/98/90 C)
        for plateau in (110.0, 98.0, 90.0):
            cmds = ["init 165.0 1000.0"]
            for k in range(1, 900 * 4):
                s = k * 0.25
                temp = plateau + (165.0 - plateau) * math.exp(-s / 60.0)
                cmds.append(f"upd {temp:.6f} {1000.0 + s:.6f}")
            alarm, _, _ = run_cpp(exe, cmds)
            assert alarm is not None and alarm * 0.25 <= 630.0
        print("PASS turned-down-not-off alarmed within 630s across plateaus")

        # 5. Pan cover + mid-cook reboot with RTC carry
        cmds = ["init 160.0 1000.0"]
        for k in range(1, 360 * 4):
            s = k * 0.25
            temp = 160.0 if s < 20.0 else 100.0 + 0.04 * (s - 20.0)
            if k == 200 * 4:
                cmds.append(f"save {1000.0 + s:.6f}")
                cmds.append(f"reboot {temp:.6f} {1000.0 + s + 1.0:.6f}")
            cmds.append(f"upd {temp:.6f} {1000.0 + s + (1.0 if k >= 200 * 4 else 0.0):.6f}")
        alarm, _, _ = run_cpp(exe, cmds)
        assert alarm is not None and 299.0 <= alarm * 0.25 <= 302.0
        print("PASS pan-cover + crash/WDT reboot with RTC carry alarmed on exact deadline")

        # 5b. The same reboot on a clock that starts again from zero, as the
        # unit's own clock does (seconds since boot). The elapsed time is
        # longer than the new uptime; the countdown must carry on, through a
        # second reset too, and alarm on the original deadline.
        for resets in ((200,), (120, 240)):
            cmds = ["init 160.0 1000.0"]
            base = 1000.0  # clock value at s = 0 on the current boot
            for k in range(1, 360 * 4):
                s = k * 0.25
                temp = 160.0 if s < 20.0 else 100.0 + 0.04 * (s - 20.0)
                if any(k == r * 4 for r in resets):
                    cmds.append(f"save {base + s:.6f}")
                    base = 0.5 - s  # the new boot: this frame is 0.5 s after it
                    cmds.append(f"reboot {temp:.6f} {base + s:.6f}")
                cmds.append(f"upd {temp:.6f} {base + s:.6f}")
            alarm, _, _ = run_cpp(exe, cmds)
            assert alarm is not None and 298.0 <= alarm * 0.25 <= 302.0, (resets, alarm)
        print("PASS reboot with the clock restarting from zero (one and two resets) alarmed on the original deadline")

        # 6. Brief 2s lid cover
        cmds = ["init 150.0 1000.0"]
        for k in range(1, 320 * 4):
            s = k * 0.25
            temp = 35.0 if (150.0 <= s <= 152.0 or 250.0 <= s <= 252.0) else 150.0
            cmds.append(f"upd {temp:.6f} {1000.0 + s:.6f}")
        alarm, flips, _ = run_cpp(exe, cmds)
        assert alarm is not None and abs(alarm * 0.25 - 300.0) <= 1.0 and flips == 0
        print("PASS brief 2s lid cover invisible (300.0s, 0 flips)")

        # 7. Low-threshold induction kettle (hot = 29 C)
        cmds_on = ["init 44.0 1000.0"] + [
            f"upd {44.0 + math.sin(2 * math.pi * (k * 0.25) / 30.0):.6f} {1000.0 + k * 0.25:.6f}"
            for k in range(1, 350 * 4)
        ]
        alarm, _, _ = run_cpp(exe, cmds_on, hot=29.0)
        assert alarm is not None and abs(alarm * 0.25 - 300.0) <= 1.0
        cmds_off = ["init 48.0 1000.0"] + [
            f"upd {22.0 + 26.0 * math.exp(-(k * 0.25) / 600.0):.6f} {1000.0 + k * 0.25:.6f}"
            for k in range(1, 1200 * 4)
        ]
        alarm_off, _, _ = run_cpp(exe, cmds_off, hot=29.0)
        assert alarm_off is None
        print("PASS induction kettle (hot=29C): ON alarms at 300s, OFF stays quiet")

        # 8. Frame-rate invariance (1 Hz vs 4 Hz) & telemetry()
        tau = 2400.0
        cmds_4hz = ["init 200.0 1000.0"]
        cmds_1hz = ["init 200.0 1000.0"]
        for k in range(1, 400 * 4 + 1):
            s = k * 0.25
            temp = 22.0 + 178.0 * math.exp(-s / tau)
            cmds_4hz.append(f"upd {temp:.6f} {1000.0 + s:.6f}")
            if k % 4 == 0:
                cmds_1hz.append(f"upd {temp:.6f} {1000.0 + s:.6f}")
        cmds_4hz.append("telem 1400.0")
        cmds_1hz.append("telem 1400.0")
        _, _, t4 = run_cpp(exe, cmds_4hz)
        _, _, t1 = run_cpp(exe, cmds_1hz)
        assert t4[0]["phase"] == "cooling" and t1[0]["phase"] == "cooling"
        assert abs(t4[0]["tau_est_s"] - tau) / tau < 0.05
        assert abs(t1[0]["tau_est_s"] - tau) / tau < 0.05
        assert abs(t4[0]["tau_est_s"] - t1[0]["tau_est_s"]) / tau < 0.03
        print(f"PASS frame-rate invariance (1Hz tau={t1[0]['tau_est_s']:.0f}s vs 4Hz tau={t4[0]['tau_est_s']:.0f}s)")

        # 9. Big pot cooling after electric coil cycling (stovesim core/coil/off_cooling_bigpot/leave)
        cmds_bigpot = []
        first = True
        for k in range(3600 * 4):
            s = k * 0.25
            if s < 600.0:
                temp = 175.0 + 30.0 * (0.5 - 0.5 * math.cos(2 * math.pi * (s % 60.0) / 60.0))
                present = True
            else:
                temp = 22.0 + (175.0 - 22.0) * math.exp(-(s - 600.0) / 5200.0)
                present = False
            now = 1000.0 + s
            if first:
                cmds_bigpot.append(f"init {temp:.6f} {now:.6f}")
                first = False
            cmds_bigpot.append(f"upd {temp:.6f} {now:.6f}")
            if present:
                cmds_bigpot.append(f"reset {now:.6f}")
        alarm_bp, _, _ = run_cpp(exe, cmds_bigpot)
        assert alarm_bp is None, f"Big pot cooling after coil cycling false-alarmed at {alarm_bp * 0.25:.1f}s"
        print("PASS big pot slow cooling after coil cycling (0 false alarms)")

        # 10. High-noise steady burner (1.5 C Gaussian corner noise, stovesim noise_gauss_corner1.5)
        rng_n = random.Random(7)
        cmds_noisy = ["init 190.0 1000.0"]
        for k in range(1, 420 * 4):
            s = k * 0.25
            temp = 190.0 + rng_n.gauss(0.0, 1.5)
            cmds_noisy.append(f"upd {temp:.6f} {1000.0 + s:.6f}")
        alarm_n, _, _ = run_cpp(exe, cmds_noisy)
        assert alarm_n is not None and 299.0 <= alarm_n * 0.25 <= 360.0, f"Noisy burner alarm out of bounds: {alarm_n}"
        print(f"PASS high-noise (1.5C sigma) steady burner alarmed at {alarm_n * 0.25:.1f}s")

        # 11. Real kitchen CSV recordings (anonymized real MLX90640 captures)
        rec_dir = HERE / "recordings"
        real_cases = [
            # Real Dec-10 electric-coil boil captures (unattended >5 min intervals -> MUST alarm at 65 C)
            ("boil_attended_1.csv", 65.0, 300.0, True),
            ("boil_attended_2.csv", 65.0, 300.0, True),
            # Real cooldowns -> MUST stay quiet
            ("slow_steel_cooldown.csv", 49.0, 300.0, False),
            ("hot_cooldown_spurious.csv", 65.0, 300.0, False),
            # Real induction rewarm creep -> MUST alarm
            ("induction_rewarm_creep.csv", 49.0, 300.0, True),
            # Real Dec-11 heavy cast-iron Dutch oven (Staub) 43.8-min lid-on cooldown -> MUST stay quiet
            ("staub_heavy_cooldown_44m.csv", 65.0, 300.0, False),
            # Real Dec-11 Staub turned down to Low with 69s electric duty-cycle dip (287s unattended tail) -> MUST alarm
            ("staub_low_duty_cycle.csv", 65.0, 240.0, True),
            # Real Dec-11 open shiny stainless pot cooldown after rolling boil -> MUST stay quiet
            ("shiny_pot_open_cooldown.csv", 65.0, 300.0, False),
            # Real Dec-11 cooling front burner overtaken by boiling back-right shiny pot -> MUST release & alarm
            ("shiny_pot_two_burner_reheat.csv", 65.0, 300.0, True),
        ]
        for fname, hot_c, dur_s, expect_alarm in real_cases:
            cmds_rec = []
            first = True
            max_seen = -1e9
            with (rec_dir / fname).open() as f:
                for row in csv.DictReader(f):
                    now = 1000.0 + float(row["t_s"])
                    temp = float(row["max_temp_c"])
                    if temp > max_seen:
                        max_seen = temp
                    mot = int(row["motion"])
                    if first:
                        cmds_rec.append(f"init {temp:.4f} {now:.4f}")
                        first = False
                    cmds_rec.append(f"upd {temp:.4f} {now:.4f}")
                    if mot:
                        cmds_rec.append(f"reset {now:.4f}")
            assert max_seen >= hot_c, f"Real trace {fname} never exceeded hot_c={hot_c} (max={max_seen:.1f}C)"
            alarm_r, _, _ = run_cpp(exe, cmds_rec, hot=hot_c, dur=dur_s)
            if expect_alarm:
                assert alarm_r is not None, f"Real trace {fname} failed to alarm"
            else:
                assert alarm_r is None, f"Real trace {fname} false-alarmed at step {alarm_r}"
        print(f"PASS {len(real_cases)}/{len(real_cases)} real kitchen recordings (boils, slow cooldowns, rewarm)")

        # 12. 50-seed Monte Carlo noise robustness at tau = 8000 s
        shape = (0.2857, 0.7143, 1.0, 0.7143, 0.2857, 0.0)
        a = math.exp(-0.25 / 5.0)
        dstart = 600.0 + max(450.0, 8000.0 * 0.12 + 330.0)
        end = 600.0 + 8000.0 * math.log((220.0 - 22.0) / (75.0 - 22.0)) + 15
        for seed in range(50):
            rng = random.Random(seed)
            corr = 0.0
            cmds = []
            first = True
            for k in range(int(end * 4) + 1):
                t = k * 0.25
                if t < 120:
                    temp = 25 + 185 * t / 120
                elif t < 600:
                    x = ((t - 120) % 48) / 8
                    i = int(x)
                    temp = 210 + 35 * (shape[i] + (shape[(i + 1) % 6] - shape[i]) * (x - i))
                else:
                    temp = 22 + (219.9995 - 22) * math.exp(-(t - 600) / 8000.0)
                if dstart <= t < dstart + 15.0:
                    temp -= 3.0
                corr = a * corr + math.sqrt(1 - a * a) * 0.5 * rng.gauss(0, 1)
                now = t + 1000.0
                if first:
                    cmds.append(f"init {temp + corr:.6f} {now:.6f}")
                    first = False
                cmds.append(f"upd {temp + corr:.6f} {now:.6f}")
                if t < 600:
                    cmds.append(f"reset {now:.6f}")
            alarm, _, _ = run_cpp(exe, cmds)
            assert alarm is None, f"Monte Carlo false alarm at seed={seed} step={alarm}"
        print("PASS 50/50 Monte Carlo noise seeds at tau=8000s (0 false alarms)")

        # 12b. Real saved shiny-kettle recordings (Dec-21 heating onset + Dec-22 quick boil -> pour ->
        # empty cooldown on same hot burner at hot=41C, where apparent drop is 1.12C over 209s).
        def load_kettle_csv(name: str):
            pts = []
            mots = []
            room_c = 22.8
            with (rec_dir / name).open() as f:
                for row in csv.DictReader(f):
                    ts = float(row["t_s"])
                    pts.append((ts, float(row["max_temp_c"])))
                    room_c = float(row["room_c"])
                    if int(row["motion"]):
                        mots.append(ts)
            return pts, mots, room_c

        onset_pts, _, onset_room = load_kettle_csv("shiny_kettle_heating_onset.csv")
        cmds_konset = [f"init {onset_pts[0][1]:.6f} 1000.000000 {onset_room:.6f}"]
        end_onset = int(round(onset_pts[-1][0] * 4))
        for k in range(1, end_onset + 1):
            dt = k * 0.25
            tc = onset_pts[-1][1]
            for i in range(1, len(onset_pts)):
                if dt <= onset_pts[i][0]:
                    u = (dt - onset_pts[i - 1][0]) / max(1e-6, onset_pts[i][0] - onset_pts[i - 1][0])
                    tc = onset_pts[i - 1][1] + u * (onset_pts[i][1] - onset_pts[i - 1][1])
                    break
            cmds_konset.append(f"upd {tc:.6f} {1000.0 + dt:.6f} {onset_room:.6f}")
        cmds_konset.append(f"telem {1000.0 + end_onset * 0.25:.6f}")
        alarm_ko, flips_ko, telem_ko = run_cpp(exe, cmds_konset, hot=41.0, dur=300.0)
        assert alarm_ko is None and telem_ko[0]["phase"] == "watching" and flips_ko == 0, (alarm_ko, flips_ko, telem_ko)

        kettle_pts, kettle_mots, kettle_room = load_kettle_csv("shiny_kettle_empty_cooldown.csv")

        def interp_kettle(dt: float) -> float:
            for i in range(1, len(kettle_pts)):
                if dt <= kettle_pts[i][0]:
                    u = (dt - kettle_pts[i - 1][0]) / max(1e-6, kettle_pts[i][0] - kettle_pts[i - 1][0])
                    return kettle_pts[i - 1][1] + u * (kettle_pts[i][1] - kettle_pts[i - 1][1])
            return kettle_pts[-1][1]

        cmds_kettle = [f"init {kettle_pts[0][1]:.6f} 1000.000000 {kettle_room:.6f}"]
        mot_idx = 0
        end_kettle = int(round(kettle_pts[-1][0] * 4))
        for k in range(1, end_kettle + 1):
            dt = k * 0.25
            cmds_kettle.append(f"upd {interp_kettle(dt):.6f} {1000.0 + dt:.6f} {kettle_room:.6f}")
            while mot_idx < len(kettle_mots) and dt >= kettle_mots[mot_idx]:
                cmds_kettle.append(f"reset {1000.0 + dt:.6f}")
                mot_idx += 1
            if k == 447 * 4:
                cmds_kettle.append(f"telem {1000.0 + dt:.6f}")
        alarm_k, flips_k, telem_k = run_cpp(exe, cmds_kettle, hot=41.0, dur=300.0)
        assert alarm_k is None and telem_k[0]["phase"] == "cooling" and flips_k <= 2, (alarm_k, flips_k, telem_k)

        # Paired control: shiny kettle left ON boiling at ~58.9 C plateau MUST alarm on deadline
        cmds_kettle_on = [f"init {kettle_pts[0][1]:.6f} 1000.000000 {kettle_room:.6f}"]
        mot_idx = 0
        for k in range(1, 520 * 4 + 1):
            dt = k * 0.25
            tc = interp_kettle(dt) if dt <= 238.0 else 58.85 + 0.15 * math.sin(2 * math.pi * dt / 25.0)
            cmds_kettle_on.append(f"upd {tc:.6f} {1000.0 + dt:.6f} {kettle_room:.6f}")
            while mot_idx < len(kettle_mots) and dt >= kettle_mots[mot_idx]:
                cmds_kettle_on.append(f"reset {1000.0 + dt:.6f}")
                mot_idx += 1
        alarm_kon, _, _ = run_cpp(exe, cmds_kettle_on, hot=41.0, dur=300.0)
        assert alarm_kon is not None and 446.0 <= alarm_kon * 0.25 <= 450.0, alarm_kon
        print("PASS saved shiny-kettle CSVs (heating onset + empty-on-burner cooldown 0 false alarms + plateau control)")

        # 12c. Saved lidded-oatmeal scoop & cool-lid replacement CSV (Dec-23 Unit 99: 70.4C open oatmeal ->
        # 52.8C cool lid placed back on -> +1.65C passive thermal equilibration to 54.49C -> tau~4900s cooldown).
        oat_pts, oat_mots, oat_room = load_kettle_csv("lidded_oatmeal_scoop_cooldown.csv")

        def interp_oat(dt: float) -> float:
            for i in range(1, len(oat_pts)):
                if dt <= oat_pts[i][0]:
                    u = (dt - oat_pts[i - 1][0]) / max(1e-6, oat_pts[i][0] - oat_pts[i - 1][0])
                    return oat_pts[i - 1][1] + u * (oat_pts[i][1] - oat_pts[i - 1][1])
            return oat_pts[-1][1]

        cmds_oat = [f"init {oat_pts[0][1]:.6f} 1000.000000 {oat_room:.6f}"]
        mot_idx = 0
        end_oat = int(round(oat_pts[-1][0] * 4))
        for k in range(1, end_oat + 1):
            dt = k * 0.25
            cmds_oat.append(f"upd {interp_oat(dt):.6f} {1000.0 + dt:.6f} {oat_room:.6f}")
            while mot_idx < len(oat_mots) and dt >= oat_mots[mot_idx]:
                cmds_oat.append(f"reset {1000.0 + dt:.6f}")
                mot_idx += 1
            if k == 681 * 4:
                cmds_oat.append(f"telem {1000.0 + dt:.6f}")
        alarm_oat, flips_oat, telem_oat = run_cpp(exe, cmds_oat, hot=41.0, dur=300.0)
        assert alarm_oat is None and telem_oat[0]["phase"] == "cooling" and flips_oat <= 3, (alarm_oat, flips_oat, telem_oat)

        # Paired control: if the burner under the lidded oatmeal pan was left ON LOW holding 54.49 C, it MUST alarm
        cmds_oat_low = [f"init {oat_pts[0][1]:.6f} 1000.000000 {oat_room:.6f}"]
        mot_idx = 0
        for k in range(1, 960 * 4 + 1):
            dt = k * 0.25
            tc = interp_oat(dt) if dt <= 644.0 else 54.49
            cmds_oat_low.append(f"upd {tc:.6f} {1000.0 + dt:.6f} {oat_room:.6f}")
            while mot_idx < len(oat_mots) and dt >= oat_mots[mot_idx]:
                cmds_oat_low.append(f"reset {1000.0 + dt:.6f}")
                mot_idx += 1
        alarm_olow, _, _ = run_cpp(exe, cmds_oat_low, hot=41.0, dur=300.0)
        assert alarm_olow is not None and alarm_olow * 0.25 <= 381.0 + 630.0, alarm_olow
        print("PASS saved lidded-oatmeal CSV (lid-equilibration cooldown 0 false alarms + low-burner plateau control)")

        # 13. 3D multi-angle thermal stove & MLX90640 camera simulation suite
        if sim_exe is not None:
            sys.stdout.flush()
            sim_cmd = [str(sim_exe)]
            if not sim_verbose and not sim_extra:
                sim_cmd.append("--quiet")
            sim_cmd.extend(sim_extra)
            subprocess.run(sim_cmd, check=True)


if __name__ == "__main__":
    main()

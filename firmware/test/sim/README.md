# 3D Multi-Angle Thermal Stove Simulator & Test Suite

A zero-dependency C++17 3D thermal raycaster and end-to-end verification suite that renders physically simulated 32×24 MLX90640 IR frames from multiple camera mounting angles and feeds them directly through the native C++11 `sdcore` firmware safety pipeline (`FlaggedPixels` → vertical flip → `sanitizeFrame` → `frameMedian` → `HandCover` → `ThermalMotionDetector` → `MaskGuard`/`AlarmInput` → `ThermalObserver`).

## Coordinate System

Right-handed kitchen coordinates in meters:
- **Origin `(0, 0, 0)`**: center of the cooktop surface (`0.76 m × 0.60 m`, standard 30" 4-burner range)
- **`+X`**: right along the cooktop (`FL = (-0.18, -0.13)`, `FR = (+0.18, -0.13)`, `BL = (-0.18, +0.13)`, `BR = (+0.18, +0.13)`)
- **`+Y`**: toward the back wall / backsplash (`y = +0.32 m`)
- **`+Z`**: upward from the cooktop surface (`z = 0`)

## Physical & Sensor Modeling

- **4×4 subpixel supersampling** per MLX90640 pixel to capture exact angular fill-factor dilution at oblique and distant mounts.
- **Stefan-Boltzmann $T^4$ radiometric integration**: each ray computes $T_{\text{rad}}^4 = \varepsilon T_{\text{surface}}^4 + (1-\varepsilon) T_{\text{room}}^4$ and averages subpixel samples in radiant flux ($T^4$) space before converting back to °C.
- **3D occlusion & recessed cookware interiors**: finite cylindrical pots/skillets with distinct outer wall, rim, lid, and recessed open-liquid surfaces (modeling tall-pot line-of-sight blocking and polished stainless steel $\varepsilon \approx 0.25$ vs. matte cast iron $\varepsilon \approx 0.92$).
- **3D animated cook actor**: torso cylinder, head sphere, and reaching/stirring arm capsule (`~33.5–35.5 °C`) to test `ThermalMotionDetector` across overhead, wall, corner, rolled, and narrow-FOV views.
- **MLX90640 sensor imperfections**: 3×3 optical PSF blur in $T^4$ space, corner-weighted per-pixel NETD Gaussian noise, OU-correlated frame drift, checkerboard subpage offset, factory bad pixels (`FlaggedPixels`), and single-pixel I2C/ADC glitch spikes (`sanitizeFrame`).
- **3D→2D automatic mask projection**: projects 3D distractor heat sources (such as a rear oven vent) into per-camera `sd::MaskRect` pixel rectangles.

## Camera Mount Presets (7 Geometries)

| Mount | Position `(x, y, z)` m | FOV | Notes |
|---|---|---|---|
| `hood_overhead` | `(0.00, +0.05, 0.72)` | 110°×75° (BAA) | Steep under-hood overhead (~84° pitch) |
| `backsplash_high` | `(0.00, +0.30, 0.62)` | 110°×75° (BAA) | High backsplash wall mount (~60° pitch) |
| `side_wall_left` | `(-0.68, -0.05, 0.56)` | 110°×75° (BAA) | Left cabinet/wall oblique mount (~39° pitch) |
| `corner_cabinet` | `(+0.55, +0.28, 0.65)` | 110°×75° (BAA) | Upper-right corner diagonal mount (~46° pitch) |
| `high_ceiling_far` | `(+0.20, +0.32, 1.15)` | 110°×75° (BAA) | Far high wall mount (~1.22 m, small pixel footprint) |
| `rolled_angled` | `(-0.42, +0.26, 0.58)` | 110°×75° (BAA) | Off-level ball-socket mount with 18° camera roll |
| `narrow_fov_hood` | `(0.00, +0.10, 1.10)` | 55°×35° (BAB) | Narrow-angle MLX90640ESF-BAB overhead mount |

## Stovetop Types Modeled

- **Electric Coil (`StovetopType::Coil`)**: glowing resistance coil disk, wide thermal conduction halo on the cooktop, and slow residual cooldown.
- **Induction (`StovetopType::Induction`)**: cool ceramic glass surface (zero glowing element or wide halo; only the ferromagnetic cookware heats) with fast heat cutoff.
- **Gas (`StovetopType::Gas`)**: raised cast-iron grates (`z = 2.5 cm`), flickering annular flame crown peeking around the cookware base (`~430–440 °C`, $\varepsilon = 0.55$), strong convective backsplash plume, and instant flame-off temperature discontinuity.

## Simulated Scenarios (15 Scenarios × 7 Mounts = 105 Cases)

1. `unattended_simmer` — Unattended 175 °C cast-iron skillet on FL; verifies exact 300 s alarm deadline and zero false motion across all angles.
2. `passive_cooling` — Cook heats pan to 215 °C, turns burner off ($\tau = 900\text{ s}$), and leaves; verifies `watching → cooling → idle` with 0 false alarms.
3. `electric_coil_cycling` — Thermostatic electric coil cycling (`185 ↔ 230 °C`, 60 s period) on smaller BR burner; verifies `active_heat = true` and on-time alarm.
4. `burner_turned_down` — Burner turned down from 190 °C to a 115 °C low plateau ($\tau = 60\text{ s}$); verifies alarm triggers once settled instead of staying stuck in cooling hold.
5. `cook_attendance` — Steady 175 °C pan over 960 s with 4 periodic cook visits & stirring; verifies `ThermalMotionDetector` resets the timer while attended and alarms ~300 s after final departure.
6. `tall_pot_occlusion` — 28 cm warm stockpot on FL vs. 195 °C skillet on FR; verifies clear line-of-sight on overhead/backsplash/corner/high/rolled/narrow mounts and confirms physical 3D occlusion attenuation on `side_wall_left`.
7. `stainless_steel_emissivity` — Open boiling polished stainless steel pot ($\varepsilon_{\text{wall}} = 0.25$, $\varepsilon_{\text{water}} = 0.96$); verifies steep mounts see into the boiling top (>65 °C) and low-threshold mode (38 °C) catches shallow side angles.
8. `oven_vent_mask_flareup` — Auto-projected 2D mask over a 140 °C rear oven vent stays quiet for 360 s, then a 285 °C flare-up engages `MaskGuard` override and alarms on deadline.
9. `hand_cover_snooze` — 4.25 s hand-in-front-of-lens hold (`2 × HandEvent::Step` at 2 s & 4 s) followed by double-tap (`HandEvent::Clear`) across all mounts.
10. `sensor_faults` — 4 factory flagged dead pixels (including one directly on the hot skillet) + 8% per-frame single-pixel glitches; verifies `FlaggedPixels` + `sanitizeFrame` keep alarm timing exact.
11. `induction_cool_glass` — Induction stovetop with cool ceramic glass (`~33 °C`) and brushed-steel kettle (`48 °C`) at `hot = 29 °C`; verifies ON alarms at 300 s and OFF cooling stays quiet across all mounts.
12. `gas_flickering_flame` — Gas stovetop with 440 °C flickering (`±28 °C`) annular flame ring around a raised saucepan + hot cast-iron grate + backsplash plume; verifies 0 false motion resets and exact 300 s alarm.
13. `gas_flame_shutoff` — Gas stovetop heated for 120 s then shut off instantly (sudden flame-off drop followed by passive cast-iron grate & skillet cooling); verifies clean `rebase()` + cooling hold with 0 false alarms.
14. `staub_heavy_cooldown` — Heavy lidded enameled cast-iron Dutch oven (calibrated to real kitchen measurement: fast surface drop $\tau = 95\text{ s}$ into ultra-slow water-filled bulk tail $\tau = 4600\text{ s}$, cooling 120→67 °C over 35 min); verifies cooling hold with 0 false alarms across all 7 mounts.
15. `two_burner_cooling_plus_shiny` — Hot front-left skillet cooling (`125→65 °C`) while a back-right open polished stainless pot heats to a rolling boil (`100 °C`); verifies `SecondaryHotSpot` dual-burner isolation (and collinear-overlap trough reheat release on `corner_cabinet`) catches the active boiling pot without waiting for the cooling burner to drop.

## Hemisphere Dome Coverage Sweep

In addition to the 105 scenario × mount cases, `sim_suite` automatically runs a 31-point equal-solid-angle (cosine-weighted) hemisphere dome sweep (`R = 0.96 m`, `{20°: 12, 35°: 8, 52°: 6, 70°: 4, 88°: 1}` azimuths — dense near the horizon where occlusion/parallax vary rapidly and sparse near the zenith where FOV barely changes, clamped in front of the `y = 0.32 m` backsplash wall) across 7 scenes covering **Coil**, **Induction**, **Gas**, **Tall Pot Occlusion**, **Polished Stainless Steel**, **Heavy Cast-Iron Dutch Oven (Staub)**, and **12" Shiny Pot Overhanging a 6" Burner**.

## Running & CI/CD Integration

`sim_suite` automatically parallelizes across available CPU cores (`-pthread`, overridable via `--jobs N`).

```bash
# Run everything locally (sdcore unit/traces + 105-case 3D sim + 7-scene dome sweep)
python3 firmware/test/run.py

# Fast sdcore-only pass (skip 3D simulation)
python3 firmware/test/run.py --no-sim

# Run 3D simulation suite & dome sweep standalone (with CI Markdown summary & JSON report)
python3 firmware/test/run.py --sim-only -- \
  --summary-md /tmp/sim-summary.md \
  --dump-preview /tmp/sim-report.json

# Run under AddressSanitizer + UBSan
python3 firmware/test/run.py --sim-only --asan -- --quiet

# Filter to a single scenario or camera mount
python3 firmware/test/run.py --sim-only -- --scenario cook_attendance --camera side_wall_left
```

In GitHub Actions (`.github/workflows/ci.yml`), `thermal-simulation` runs as a dedicated job in parallel with `safety-tests` (`--no-sim`), `firmware-build`, and `hardware-check`, writing the 10×7 results matrix and dome coverage table to `$GITHUB_STEP_SUMMARY` and uploading `stovedetector-3d-sim-report` as a build artifact.

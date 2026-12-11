# StoveDetector

An open-source, thermal-camera unattended-stove alarm built on a **Seeed XIAO ESP32-S3** and an **MLX90640 32×24 IR sensor** (~$55 BOM).

> **Prefer a ready-to-mount unit?** Pre-assembled, FCC-tested units (with an ETL-listed 5 ft USB-C power adapter, adhesive ball mount, cord clips, and optional SMS/voice/WhatsApp alerts with family sharing — no subscription) are available at **[stovedetector.com/buy](https://stovedetector.com/buy)**.

- **Works 100% offline** — dedicated Core 1 safety task (`4 Hz`, hardware watchdog, local piezo alarm, RTC countdown preservation across reboots).
- **Control-systems cooling observer (`sd::ThermalObserver`)** — estimates Newton's cooling time constant $\tau$ in log excess temperature with O(1) shift-invariant recursive least squares, cleanly distinguishing passive cooling from steady simmering, electric coil cycling, and turned-down-not-off burners.
- **2-tap Nyquist motion notch & per-pixel plume flutter gate (`sd::ThermalMotionDetector`)** — averages consecutive frames (`0.5 * (x[n] + x[n-1])`) to place an exact spectral null at $f_s/2$ (cancelling MLX90640 chessboard flicker), and tracks an EMA of per-pixel back-to-back sign reversals to suppress turbulent steam, hood-fan drafts, and hot-air appliance plumes while passing monotonic human motion intact.
- **No cloud required** — optional WiFi setup portal (`StoveDetector-XXXX`), embedded live 32×24 thermal web dashboard (`http://stovedetector.local`), and optional HTTP/HTTPS webhook notifications (Home Assistant, ntfy.sh, Pushover, Discord, Slack, or custom endpoint).
- **Hand-over-sensor snooze** — hold a hand over the lens (`+15 min` per 3 s hold, up to 60 min); double-tap to unsnooze.
- **Open-source R5 hardware** — KiCad 9 schematic & PCB, ready-to-order JLCPCB Gerbers/BOM/CPL, and 3D-printable PETG snap-fit enclosure with ball-socket mount.

## Repository Layout

```text
├── firmware/
│   ├── platformio.ini         # ESP32-S3 (Seeed XIAO R5 default + DevKitC env)
│   ├── partitions.csv         # 8 MB flash partition table
│   ├── lib/sdcore/src/        # Pure C++11, zero-heap safety core (host-testable)
│   │   ├── thermal_observer.* # EW-RLS cooling observer & single safety clock
│   │   ├── frame.*            # Glitch sanitization, pixel masking & MaskGuard
│   │   ├── flagged_pixels.*   # MLX90640 factory bad-pixel interpolation
│   │   ├── thermal_motion.*   # Human attendance motion detection
│   │   └── hand_cover.*       # Hand-over-sensor snooze gesture
│   ├── src/                   # Lean ESP32-S3 firmware (~900 lines)
│   │   ├── config.h           # R5 pinout and defaults
│   │   ├── hardware.*         # MLX90640 driver (I2C timeout/recovery) + piezo
│   │   ├── settings.*         # NVS settings
│   │   ├── safety.*           # Core 1 safety task + RTC reboot carry
│   │   ├── web.*              # Core 0 WiFi portal, thermal UI & webhooks
│   │   └── main.cpp           # Entry point
│   └── test/                  # Native C++17 test suite (g++ -Wall -Wextra -Werror)
│       └── sim/               # 3D multi-angle thermal stove & MLX90640 camera simulator
├── hardware/
│   ├── pcb/                   # XIAO Carrier R5 (KiCad 9 + JLCPCB manufacturing pack)
│   └── enclosure/             # 3D-printable V1 R5 case + ball-socket mount (STL/STEP)
└── docs/
    └── thermal-observer-design.md
```

## Quick Start

### 1. Build & Flash Firmware

Requires [PlatformIO](https://platformio.org/):

```bash
cd firmware
pio run -t upload
pio device monitor
```

### 2. Breadboard / R5 Wiring (Seeed XIAO ESP32-S3)

| Signal | XIAO Pin | GPIO |
|---|---|---|
| MLX90640 `SDA` | `D4` | GPIO 5 |
| MLX90640 `SCL` | `D5` | GPIO 6 |
| MLX90640 `VIN` / `GND` | `3V3` / `GND` | — |
| Piezo `+` (or PAM8904 `DIN`) | `D10` (legacy `D3`) | GPIO 9 (GPIO 4) |
| Piezo `-` return | `D9` (or `GND`) | GPIO 8 |

Using an ESP32-S3-DevKitC-1 instead? Flash with `pio run -e devkitc -t upload` (`SDA=8, SCL=9, Buzzer=4`).

### 3. Optional WiFi & Web Dashboard

1. On first boot, connect to the WiFi access point **`StoveDetector-XXXX`** and enter your WiFi credentials (or ignore it — the alarm works completely offline).
2. Open **`http://stovedetector.local`** (or the IP printed on serial) to view the live thermal heatmap, real-time `ThermalObserver` telemetry (`excess_c`, `tau_est_s`, `active_heat`, `remaining_s`), snooze controls, and settings.
3. Hold the **BOOT** button for 5 seconds at any time to reopen the WiFi setup portal.

### 4. Optional Webhook Alerts (Home Assistant / ntfy.sh / Custom)

Paste any `http://` or `https://` URL into **Webhook URL** in the web dashboard. On `alarm` and `cleared` transitions, StoveDetector sends a JSON `POST`:

```json
{
  "device": "StoveDetector-A1B2",
  "event": "alarm",
  "phase": "alarm",
  "max_temp_c": 168.4,
  "excess_c": 146.4,
  "active_heat": true,
  "elapsed_s": 300.2,
  "remaining_s": 0.0
}
```

**Fastest phone push (`ntfy.sh`):** Install the [ntfy](https://ntfy.sh) app, pick a private topic, and paste `https://ntfy.sh/your-private-topic` into **Webhook URL**.

**Home Assistant automation (`automations.yaml`):**

```yaml
alias: StoveDetector Alert
trigger:
  - platform: webhook
    webhook_id: stovedetector_alert
    local_only: true
action:
  - service: notify.mobile_app_your_phone
    data:
      title: "{{ 'Stove Alarm!' if trigger.json.event == 'alarm' else 'Stove Cleared' }}"
      message: >
        {{ trigger.json.device }}: {{ trigger.json.max_temp_c | round(0) }}°C
        ({{ trigger.json.phase }}, {{ trigger.json.elapsed_s | round(0) }}s elapsed)
```

Then set **Webhook URL** on the device to `http://homeassistant.local:8123/api/webhook/stovedetector_alert` and click **Test Webhook**.

### 5. Pre-Built Releases (No PlatformIO Required)

Download `stovedetector-r5-merged.bin` from [GitHub Releases](../../releases) and flash directly at offset `0x0`:

```bash
esptool.py --chip esp32s3 write_flash 0x0 stovedetector-r5-merged.bin
```

## How the Safety Algorithm Works

```mermaid
flowchart LR
  Sensor["MLX90640 32x24 IR (4 Hz)"] --> Sanitize["sanitizeFrame (spike & bad-px fix)"]
  Sanitize --> Mask["MaskGuard (200 C scorching override)"]
  Sanitize --> Notch["2-tap Nyquist Notch [0.5, 0.5]"]
  Sanitize --> Hand["HandCover (3 s hold snooze / 2x tap clear)"]
  Mask --> Obs["ThermalObserver (EW-RLS in ln(T - T_room))"]
  Notch --> Motion["ThermalMotionDetector (30-42 C body centroid)"]
  Motion -- "human present" --> Obs
  Obs -- "alarm & not snoozed" --> Piezo["Core 1 Piezo Alarm + RTC Carry"]
  Hand --> Piezo
  Obs -. "atomic snapshot" .-> Web["Core 0 WiFi UI & Webhooks (optional)"]
```

`sd::ThermalObserver` models the cooktop as a first-order thermal RC plant in log excess temperature $y(t) = \ln(\max(T - T_{\text{room}},\, 5\text{ °C}))$, where passive Newton cooling is a straight line with slope $-1/\tau$. See [docs/thermal-observer-design.md](docs/thermal-observer-design.md) for the state machine, mathematical derivation, Nyquist notch filter details, debuggable telemetry fields, and benchmark results.

## Running the C++ Safety Tests

No ESP32 hardware required — compiles `firmware/lib/sdcore/src/*.cpp` and the 3D multi-angle thermal stove simulator natively with `g++`, running unit, synthetic kitchen, Monte Carlo, 5 anonymized real-kitchen recordings (`firmware/test/recordings/`), and the 91-case multi-angle 3D simulation suite:

```bash
python3 firmware/test/run.py
python3 firmware/test/run.py --no-sim     # unit, traces, Monte Carlo & real recordings only
python3 firmware/test/run.py --sim-only   # 7-mount x 13-scenario 3D sim (coil/induction/gas) & dome sweep
python3 firmware/test/run.py --asan       # AddressSanitizer + UBSan
```

See [firmware/test/sim/README.md](firmware/test/sim/README.md) for the 3D thermal camera model, stovetop physics, mounting presets, and scenario details.

### Real 24×32 Thermal Frame Cubes

- **Download existing cubes:** `stovedetector-real-frame-cubes-v1.zip` (20,007 anonymized real MLX90640 24×32 frames across 94 min of real boiling & cooling) is attached to [GitHub Releases](../../releases).
- **Record your own from any unit over WiFi:**
  ```bash
  python3 firmware/tools/record_frames.py http://stovedetector.local -o my_pot.jsonl.gz --csv my_pot.csv
  ```

## Hardware

Full R5 PCB files (KiCad 10 + JLCPCB BOM/CPL/Gerbers) and 3D-printable enclosure STLs/STEPs live under [hardware/](hardware/README.md).

If you would rather not solder or 3D-print one, assembled units built on this same R5 hardware and safety core are available at [stovedetector.com/buy](https://stovedetector.com/buy).

## Local Network & Security Note

The open-source DIY firmware is designed for a **trusted local home network** (similar to ESPHome, Tasmota, or local Home Assistant integrations):

- The local web dashboard (`http://stovedetector.local`) and `/api/*` endpoints (`/api/status`, `/api/frame`, `/api/settings`, `/api/snooze`, `/api/webhook-test`) are unauthenticated on your LAN. Do not port-forward or expose the device directly to the public internet.
- During initial Wi-Fi provisioning (or if Wi-Fi is unreachable), the temporary `StoveDetector-XXXX` setup access point is open and shuts down automatically once connected.
- HTTPS webhook delivery accepts self-signed LAN certificates (`setInsecure()`) so it works out of the box with local Home Assistant / ntfy instances; avoid pointing webhooks at untrusted hosts or embedding high-privilege secrets in webhook URLs.

## Safety Disclaimer

StoveDetector is an **assistive reminder**, not a certified life-safety or fire-suppression device. Always monitor active cooking and maintain working UL-listed smoke detectors in your home.

## License

[MIT](LICENSE) — see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for third-party licenses linked into pre-built release binaries.

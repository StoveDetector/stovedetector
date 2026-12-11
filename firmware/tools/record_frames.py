#!/usr/bin/env python3
"""Record live 24x32 MLX90640 thermal frame cubes from a StoveDetector unit.

Zero external dependencies (Python 3 stdlib only). Polls `/api/frame` and
`/api/status` over WiFi and writes a compact gzipped JSON-Lines frame cube
(`.jsonl.gz`) plus an optional 1 Hz CSV summary for `firmware/test/recordings/`.

Examples:
    python3 firmware/tools/record_frames.py http://stovedetector.local -o pot_boil.jsonl.gz
    python3 firmware/tools/record_frames.py http://192.168.1.42 -d 600 --hz 2 -o simmer.jsonl.gz --csv simmer.csv
"""

import argparse
import csv
import gzip
import json
import sys
import time
import urllib.request


def fetch_json(url: str, timeout: float = 3.0) -> dict:
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def main():
    ap = argparse.ArgumentParser(description="Record 24x32 thermal frame cubes from StoveDetector")
    ap.add_argument("base_url", help="Device URL, e.g. http://stovedetector.local")
    ap.add_argument("-o", "--out", default="recording.jsonl.gz", help="Output .jsonl.gz frame cube path")
    ap.add_argument("--csv", default=None, help="Optional CSV output (t_s,max_temp_c,room_c,motion)")
    ap.add_argument("-d", "--duration", type=float, default=0.0, help="Seconds to record (0 = until Ctrl-C)")
    ap.add_argument("--hz", type=float, default=2.0, help="Target polling rate in Hz (default: 2.0)")
    args = ap.parse_args()

    base = args.base_url.rstrip("/")
    period = 1.0 / max(0.2, min(4.0, args.hz))
    t0 = time.monotonic()
    frames = 0

    csv_fh = open(args.csv, "w", newline="") if args.csv else None
    csv_w = csv.writer(csv_fh) if csv_fh else None
    if csv_w:
        csv_w.writerow(["t_s", "max_temp_c", "room_c", "motion"])

    print(f"Recording 24x32 frames from {base} -> {args.out} (Ctrl-C to stop)")
    try:
        with gzip.open(args.out, "wt", encoding="utf-8") as gz:
            while True:
                loop_start = time.monotonic()
                elapsed = loop_start - t0
                if args.duration > 0 and elapsed >= args.duration:
                    break
                try:
                    fr = fetch_json(f"{base}/api/frame")
                    st = fetch_json(f"{base}/api/status")
                    rec = {
                        "t_s": round(elapsed, 3),
                        "rows": fr["rows"],
                        "cols": fr["cols"],
                        "pixels": fr["pixels"],
                        "max_temp_c": round(float(st.get("max_temp_c", 0.0)), 2),
                        "room_c": round(float(st.get("room_median_c", 22.0)), 2),
                        "motion": 1 if st.get("motion") else 0,
                        "phase": st.get("phase", "idle"),
                    }
                    gz.write(json.dumps(rec, separators=(",", ":")) + "\n")
                    if csv_w:
                        csv_w.writerow([round(elapsed, 2), rec["max_temp_c"], rec["room_c"], rec["motion"]])
                    frames += 1
                    if frames % 10 == 0:
                        print(f"  t={elapsed:6.1f}s  frames={frames:4d}  max={rec['max_temp_c']:5.1f}C  phase={rec['phase']}", flush=True)
                except Exception as exc:
                    print(f"  [warn] t={elapsed:.1f}s fetch failed: {exc}", file=sys.stderr)
                sleep_s = period - (time.monotonic() - loop_start)
                if sleep_s > 0:
                    time.sleep(sleep_s)
    except KeyboardInterrupt:
        pass
    finally:
        if csv_fh:
            csv_fh.close()
    print(f"Saved {frames} frames to {args.out}")


if __name__ == "__main__":
    main()

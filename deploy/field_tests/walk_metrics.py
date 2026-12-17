"""Summarize pitch and knee excursions from a recorded WALK and score measured speed."""
from __future__ import annotations

import argparse
import csv
import math
import re
import statistics
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="directory containing servo_telemetry.csv")
    parser.add_argument("--skip-seconds", type=float, default=0.8, help="exclude the WALK startup (default 0.8 s)")
    parser.add_argument("--distance-m", type=float, help="measured signed forward displacement over the full WALK")
    args = parser.parse_args()
    if not math.isfinite(args.skip_seconds) or args.skip_seconds < 0:
        parser.error("--skip-seconds must be finite and nonnegative")
    if args.distance_m is not None and not math.isfinite(args.distance_m):
        parser.error("--distance-m must be finite")

    with (args.session / "servo_telemetry.csv").open(encoding="utf-8", newline="") as file:
        walk = [row for row in csv.DictReader(file) if row["state"] == "3"]
    if len(walk) < 2:
        parser.error("no WALK interval in this session")
    start_ms = int(walk[0]["t_ms"])
    duration = (int(walk[-1]["t_ms"]) - start_ms) / 1000
    steady = [row for row in walk if int(row["t_ms"]) - start_ms >= 1000 * args.skip_seconds]
    print(f"{args.session.name}: WALK {duration:.2f} s ({len(walk)} samples); analysis uses {len(steady)} samples after {args.skip_seconds:g} s")
    if len(steady) >= 2:
        print("P95 - P5 excursion (degrees)")
        print("| joint | measured | target | raw target |")
        print("|---|---:|---:|---:|")
        for side in ("left", "right"):
            for joint in ("hip_pitch", "knee"):
                name = f"{side}_{joint}"
                spans = []
                for kind in ("q", "target", "raw_target"):
                    column = f"{kind}_{name}"
                    values = [float(row[column]) for row in steady if row.get(column)]
                    finite = [value for value in values if math.isfinite(value)]
                    if len(finite) < 2:
                        spans.append("—")
                        continue
                    cuts = statistics.quantiles(finite, n=20, method="inclusive")
                    spans.append(f"{math.degrees(cuts[18] - cuts[0]):.2f}")
                print(f"| {name} | " + " | ".join(spans) + " |")

    if args.distance_m is not None:
        metadata = (args.session / "test.txt").read_text(encoding="utf-8")
        match = re.search(r"\bWALK vx=([0-9.eE+-]+) m/s", metadata)
        vx = float(match[1]) if match else 0
        if duration <= 0 or vx <= 0 or "place=floor" not in metadata:
            parser.error("speed comparison requires a floor WALK with positive command and duration")
        speed = args.distance_m / duration
        ratio = speed / vx
        comparison = "at or above" if ratio >= 0.67 else "below"
        print(f"Measured forward speed {speed:.3f} m/s; command ratio {ratio:.3f} ({comparison} 0.67)")


if __name__ == "__main__":
    main()

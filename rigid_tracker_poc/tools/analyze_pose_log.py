#!/usr/bin/env python3
"""Summarize a CSV recorded by run_tracker.py --record for physical tests."""

from __future__ import annotations

import argparse
import csv
import math
from collections import Counter
from pathlib import Path

import numpy as np


def column(rows: list[dict[str, str]], name: str) -> np.ndarray:
    return np.array([float(row[name]) for row in rows if row[name] != ""], dtype=np.float64)


def main() -> int:
    parser = argparse.ArgumentParser(description="Report pose statistics from a tracker CSV")
    parser.add_argument("csv_path")
    parser.add_argument("--exclude-first-s", type=float, default=0.0, help="ignore startup samples before time >= first_time + value")
    args = parser.parse_args()
    path = Path(args.csv_path)
    with path.open("r", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise SystemExit("CSV has no rows")
    start = float(rows[0]["time_s"]) + args.exclude_first_s
    rows = [row for row in rows if float(row["time_s"]) >= start]
    valid = [row for row in rows if row["valid"] == "1"]
    print(f"File: {path}")
    print(f"Frames after exclusion: {len(rows)}; valid: {len(valid)} ({100.0 * len(valid) / max(len(rows), 1):.2f}%)")
    if len(rows) >= 2:
        duration = float(rows[-1]["time_s"]) - float(rows[0]["time_s"])
        print(f"Logged interval: {duration:.3f} s; processed rate: {(len(rows)-1)/max(duration, 1e-9):.2f} fps")
    if not valid:
        reasons = Counter(row["reason"] for row in rows)
        print(f"Failure reasons: {dict(reasons)}")
        return 1
    counts = Counter(row["used_ids"] for row in valid)
    print("Valid visible-ID combinations:")
    for ids, count in sorted(counts.items(), key=lambda item: -item[1]):
        print(f"  {ids or '(empty)':24s} {count:6d} frames")
    print(f"Mean reprojection RMSE: {np.mean(column(valid, 'raw_reproj_rmse_px')):.4f} px; max: {np.max(column(valid, 'raw_reproj_max_px')):.4f} px")

    for prefix, label in [("raw", "RAW PnP"), ("filtered", "FILTERED")]:
        pos = np.column_stack([column(valid, f"{prefix}_{axis}_m") for axis in "xyz"])
        print(f"{label} position:")
        for index, axis in enumerate("XYZ"):
            values = pos[:, index] * 1000.0
            print(
                f"  {axis}: mean={np.mean(values):9.3f} mm  std={np.std(values):7.3f}  "
                f"min={np.min(values):9.3f}  max={np.max(values):9.3f}  range={np.ptp(values):7.3f} mm"
            )
        rpy = np.column_stack([column(valid, f"{prefix}_{name}_deg") for name in ("roll", "pitch", "yaw")])
        print(f"{label} Euler:")
        for index, axis in enumerate(("Roll", "Pitch", "Yaw")):
            values = rpy[:, index]
            print(
                f"  {axis:5s}: mean={np.mean(values):8.3f} deg  std={np.std(values):6.3f}  "
                f"min={np.min(values):8.3f}  max={np.max(values):8.3f}  range={np.ptp(values):6.3f} deg"
            )
        q = np.column_stack([column(valid, f"{prefix}_q{name}") for name in ("x", "y", "z", "w")])
        print(f"{label} quaternion norm: mean={np.mean(np.linalg.norm(q, axis=1)):.8f}, max deviation={np.max(np.abs(np.linalg.norm(q, axis=1)-1.0)):.3e}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

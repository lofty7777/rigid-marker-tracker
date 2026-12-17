#!/usr/bin/env python3
"""Read-only real-experiment analysis for rigid_tracker_poc CSV logs."""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from experiment_analysis.accuracy import AccuracyInputError
from experiment_analysis.report import AnalysisConfig, run_analysis
from experiment_analysis.schema import SchemaError, load_experiment_csv


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Analyze rigid tracker CSV logs: stability, conditioned accuracy, tracking and filtering.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("csv_path", help="pose CSV recorded by rigid_tracker_poc")
    parser.add_argument("-o", "--output-dir", help="report directory; default reports/<csv>_<timestamp>")
    parser.add_argument("--experiment-type", choices=("static", "position", "rotation", "tracking", "filter", "mixed"), default="mixed")
    parser.add_argument("--condition", default="", help="free-text device/distance/lighting condition")

    position = parser.add_argument_group("position accuracy (optional physical truth)")
    position.add_argument("--actual-distance-mm", type=float, help="known signed movement between initial and final hold windows, in mm")
    position.add_argument("--position-axis", choices=("x", "y", "z"), default="x", help="axis of the known movement")

    rotation = parser.add_argument_group("rotation accuracy (optional physical truth)")
    rotation.add_argument("--actual-rotation-deg", type=float, help="known signed rotation angle from initial to final hold windows, in degrees")
    rotation.add_argument("--rotation-axis", choices=("x", "y", "z"), default="z", help="axis of the known rotation")
    rotation.add_argument("--rotation-frame", choices=("target", "camera"), default="target", help="frame in which the known relative rotation is defined")

    windows = parser.add_argument_group("truth window / loss / lag settings")
    windows.add_argument("--baseline-samples", type=int, default=10, help="first valid complete poses treated as the initial hold")
    windows.add_argument("--end-samples", type=int, default=10, help="last valid complete poses treated as the final hold")
    windows.add_argument("--loss-threshold-s", type=float, default=0.5, help="minimum tracking gap counted as long loss")
    windows.add_argument("--max-lag-ms", type=float, default=300.0, help="maximum filtered/raw lag searched by cross-correlation")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    source = Path(args.csv_path)
    output = Path(args.output_dir) if args.output_dir else Path("reports") / f"{source.stem}_{time.strftime('%Y%m%d_%H%M%S')}"
    config = AnalysisConfig(
        output_dir=output,
        experiment_type=args.experiment_type,
        condition=args.condition,
        actual_distance_mm=args.actual_distance_mm,
        position_axis=args.position_axis,
        actual_rotation_deg=args.actual_rotation_deg,
        rotation_axis=args.rotation_axis,
        rotation_frame=args.rotation_frame,
        baseline_samples=args.baseline_samples,
        end_samples=args.end_samples,
        loss_threshold_s=args.loss_threshold_s,
        max_lag_ms=args.max_lag_ms,
    )
    try:
        if config.baseline_samples < 1 or config.end_samples < 1:
            raise AccuracyInputError("baseline/end samples must be positive")
        if config.baseline_samples + config.end_samples < 2:
            raise AccuracyInputError("truth windows need at least two samples")
        if config.loss_threshold_s < 0.0 or config.max_lag_ms <= 0.0:
            raise AccuracyInputError("loss threshold must be nonnegative and max lag must be positive")
        data = load_experiment_csv(source)
        output_path, result = run_analysis(data, config)
    except (SchemaError, AccuracyInputError, ValueError, OSError) as error:
        print(f"分析失败：{error}", file=sys.stderr)
        return 2
    counts = result["tracking_stability"]["frame_counts"]
    print(f"分析完成：{counts['valid_rows']}/{counts['total_rows']} 有效帧 ({counts['valid_percent']:.2f}%)")
    print(f"报告目录：{output_path}")
    print("  report.md")
    print("  analysis.json")
    print("  statistics_summary.csv")
    print(f"  figures/ ({len(result['outputs']['figures'])} PNG)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

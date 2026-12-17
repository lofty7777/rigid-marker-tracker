"""Windows entry point for the single-camera rigid multi-marker prototype."""

from __future__ import annotations

import argparse
import sys

from rigid_tracker.application import RuntimeOptions, run_from_cli


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Phase-1 single-camera rigid multi-marker tracker")
    parser.add_argument("--target", default="configs/demo_target.json", help="rigid target JSON")
    source_group = parser.add_mutually_exclusive_group()
    source_group.add_argument("--camera", type=int, default=None, help="OpenCV USB/virtual camera index (default: 0)")
    source_group.add_argument("--url", default=None, help="HTTP/RTSP phone camera stream, e.g. http://192.168.1.23:8080/video")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--fourcc", default="MJPG")
    parser.add_argument("--calibration", default=None, help="camera intrinsics JSON from tools/calibrate_camera.py")
    parser.add_argument("--record", default=None, help="record raw and filtered poses to this CSV")
    parser.add_argument("--no-filter", action="store_true", help="display raw PnP instead of SLERP/LERP output")
    parser.add_argument("--position-alpha", type=float, default=0.35)
    parser.add_argument("--rotation-alpha", type=float, default=0.25)
    parser.add_argument("--headless", action="store_true", help="do not open the result window")
    parser.add_argument("--max-seconds", type=float, default=None, help="stop automatically (useful for smoke tests)")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    camera_source: int | str = args.url if args.url is not None else (args.camera if args.camera is not None else 0)
    options = RuntimeOptions(
        camera_source=camera_source,
        width=args.width,
        height=args.height,
        fps=args.fps,
        fourcc=args.fourcc,
        calibration_path=args.calibration,
        record_csv=args.record,
        filter_enabled=not args.no_filter,
        position_alpha=args.position_alpha,
        rotation_alpha=args.rotation_alpha,
        display=not args.headless,
        max_seconds=args.max_seconds,
    )
    try:
        return run_from_cli(args.target, options)
    except (OSError, ValueError, RuntimeError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

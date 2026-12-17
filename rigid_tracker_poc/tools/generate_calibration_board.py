#!/usr/bin/env python3
"""Generate an asymmetric checkerboard image and millimetre-sized SVG."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2

from rigid_tracker.printable import render_checkerboard, save_printable_svg


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--inner-cols", type=int, default=9)
    parser.add_argument("--inner-rows", type=int, default=6)
    parser.add_argument("--square-mm", type=float, default=25.0)
    parser.add_argument("--output", default="generated/calibration_checkerboard")
    args = parser.parse_args()
    board = render_checkerboard(args.inner_cols, args.inner_rows, args.square_mm / 1000.0)
    stem = Path(args.output)
    png, svg = stem.with_suffix(".png"), stem.with_suffix(".svg")
    png.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(png), board.texture)
    save_printable_svg(board.texture, board.width_m, board.height_m, svg, "Camera calibration checkerboard")
    print(f"Inner corners: {args.inner_cols}x{args.inner_rows}; square: {args.square_mm:.2f} mm")
    print(f"Board size including white border: {board.width_m * 1000:.1f} x {board.height_m * 1000:.1f} mm")
    print(f"PNG: {png}; print at 100%: {svg}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Generate a printable rigid target and its matching JSON is the source of truth."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2

from rigid_tracker.printable import render_target_board, save_printable_svg
from rigid_tracker.targets import load_target


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", default="configs/demo_target.json")
    parser.add_argument("--output", default="generated/demo_target")
    parser.add_argument("--pixels-per-mm", type=float, default=10.0)
    args = parser.parse_args()
    target = load_target(args.target)
    board = render_target_board(target, pixels_per_mm=args.pixels_per_mm)
    stem = Path(args.output)
    png_path = stem.with_suffix(".png")
    svg_path = stem.with_suffix(".svg")
    png_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(png_path), board.texture)
    save_printable_svg(board.texture, board.width_m, board.height_m, svg_path, target.name)
    print(f"Target: {target.name}; IDs={list(target.marker_ids)}; marker={target.marker_size_m * 1000:.2f} mm nominal")
    print(f"Printable board: {board.width_m * 1000:.2f} x {board.height_m * 1000:.2f} mm")
    print(f"PNG: {png_path} ({board.width_px}x{board.height_px})")
    print(f"Print SVG at 100%: {svg_path}")
    print("After printing, measure a marker edge with calipers and update marker_size_m if print scaling differs.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

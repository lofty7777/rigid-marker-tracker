#!/usr/bin/env python3
"""Generate exact A4 300-DPI PNG sheets for the target and checkerboard."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from rigid_tracker.printable import (
    render_checkerboard,
    render_target_board,
    save_png_with_dpi,
)
from rigid_tracker.targets import load_target


DPI = 300


def centered_page(board_pixels: np.ndarray, page_width: int, page_height: int) -> np.ndarray:
    h, w = board_pixels.shape[:2]
    if w > page_width or h > page_height:
        raise ValueError(f"board {w}x{h} does not fit A4 page {page_width}x{page_height}")
    page = np.full((page_height, page_width, 3), 255, dtype=np.uint8)
    x = (page_width - w) // 2
    y = (page_height - h) // 2
    page[y : y + h, x : x + w] = board_pixels
    return page


def label_target_page(page: np.ndarray, number: int, marker_ids: tuple[int, ...]) -> np.ndarray:
    """Add a large human-readable target number without touching marker geometry."""

    labelled = page.copy()
    digit = str(number)
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale, thickness = 16.0, 36
    (digit_w, digit_h), baseline = cv2.getTextSize(digit, font, scale, thickness)
    x = (labelled.shape[1] - digit_w) // 2
    y = 760
    cv2.putText(labelled, digit, (x, y), font, scale, (0, 0, 0), thickness, cv2.LINE_AA)
    subtitle = f"TARGET {number}   IDs: " + "  ".join(map(str, marker_ids))
    subtitle_scale, subtitle_thickness = 2.1, 6
    (sub_w, _), _ = cv2.getTextSize(subtitle, font, subtitle_scale, subtitle_thickness)
    cv2.putText(
        labelled,
        subtitle,
        ((labelled.shape[1] - sub_w) // 2, 3170),
        font,
        subtitle_scale,
        (0, 0, 0),
        subtitle_thickness,
        cv2.LINE_AA,
    )
    return labelled


def main() -> int:
    project = Path(__file__).resolve().parents[1]
    output = project / "print"
    pixels_per_mm = DPI / 25.4
    # ISO A4 at 300 DPI: 210 mm x 297 mm and 297 mm x 210 mm.
    portrait = (2480, 3508)
    landscape = (3508, 2480)

    target = load_target(project / "configs" / "demo_target.json")
    target_board = render_target_board(target, pixels_per_mm=pixels_per_mm)
    target_page = centered_page(target_board.texture, *portrait)
    target_path = output / "A4_target_board_300dpi.png"
    save_png_with_dpi(target_page, target_path, DPI)

    labelled_paths: list[Path] = []
    for number, config_name, target_definition in (
        (1, "demo_target.json", target),
        (2, "demo_target_b.json", load_target(project / "configs" / "demo_target_b.json")),
    ):
        board = render_target_board(target_definition, pixels_per_mm=pixels_per_mm)
        page = centered_page(board.texture, *portrait)
        labelled = label_target_page(page, number, target_definition.marker_ids)
        path = output / f"A4_target_{number}_labelled_300dpi.png"
        save_png_with_dpi(labelled, path, DPI)
        labelled_paths.append(path)

    # Keep 25 mm squares for compatibility with the UI defaults. The white A4
    # page itself supplies the surrounding quiet area; a small white guard is
    # included in the rendered patch so the black grid remains far from printer
    # non-printable margins.
    checker = render_checkerboard(
        9,
        6,
        0.025,
        border_quiet_m=0.005,
        pixels_per_mm=pixels_per_mm,
    )
    checker_page = centered_page(checker.texture, *landscape)
    checker_path = output / "A4_camera_calibration_300dpi.png"
    save_png_with_dpi(checker_page, checker_path, DPI)

    print(f"A4 portrait target: {target_path} ({target_page.shape[1]}x{target_page.shape[0]} @ {DPI} DPI)")
    for path in labelled_paths:
        print(f"A4 labelled target: {path} (2480x3508 @ {DPI} DPI)")
    print(f"A4 landscape checkerboard: {checker_path} ({checker_page.shape[1]}x{checker_page.shape[0]} @ {DPI} DPI)")
    print("Print both at Actual size / 100% scaling. Measured sizes: marker 40 mm, squares 25 mm.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

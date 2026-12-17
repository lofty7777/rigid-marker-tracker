"""Render configured targets and calibration patterns as printable assets."""

from __future__ import annotations

import base64
import binascii
import io
import math
import struct
import zlib
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from .targets import TargetDefinition


@dataclass(frozen=True)
class RenderedBoard:
    texture: np.ndarray
    pixels_per_meter: float
    left_bound_m: float
    top_bound_m: float
    width_m: float
    height_m: float

    @property
    def width_px(self) -> int:
        return int(self.texture.shape[1])

    @property
    def height_px(self) -> int:
        return int(self.texture.shape[0])


def save_printable_svg(png: np.ndarray, width_m: float, height_m: float, path: str | Path, title: str) -> None:
    """Embed a raster in an SVG whose physical dimensions are in millimetres."""

    ok, encoded = cv2.imencode(".png", png)
    if not ok:
        raise RuntimeError("could not encode board PNG")
    payload = base64.b64encode(encoded.tobytes()).decode("ascii")
    width_mm, height_mm = width_m * 1000.0, height_m * 1000.0
    svg = f'''<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink"
     width="{width_mm:.3f}mm" height="{height_mm:.3f}mm" viewBox="0 0 {width_mm:.3f} {height_mm:.3f}">
  <title>{title}</title>
  <rect x="0" y="0" width="{width_mm:.3f}" height="{height_mm:.3f}" fill="white"/>
  <image x="0" y="0" width="{width_mm:.3f}" height="{height_mm:.3f}" preserveAspectRatio="none"
         href="data:image/png;base64,{payload}"/>
</svg>
'''
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(svg, encoding="utf-8")


def save_png_with_dpi(image_bgr: np.ndarray, path: str | Path, dpi: float) -> None:
    """Write a PNG and insert a pHYs chunk so image viewers know its physical scale."""

    if dpi <= 0.0:
        raise ValueError("dpi must be positive")
    ok, encoded = cv2.imencode(".png", image_bgr, [cv2.IMWRITE_PNG_COMPRESSION, 6])
    if not ok:
        raise RuntimeError("could not encode PNG")
    png = encoded.tobytes()
    signature = png[:8]
    if signature != b"\x89PNG\r\n\x1a\n":
        raise RuntimeError("unexpected PNG signature")
    # IHDR is always the first chunk: 4-byte length, 4-byte type, data, CRC.
    ihdr_length = struct.unpack(">I", png[8:12])[0]
    ihdr_end = 8 + 12 + ihdr_length
    pixels_per_metre = int(round(dpi / 0.0254))
    payload = struct.pack(">IIB", pixels_per_metre, pixels_per_metre, 1)
    chunk_type = b"pHYs"
    crc = binascii.crc32(chunk_type + payload) & 0xFFFFFFFF
    phys_chunk = struct.pack(">I", len(payload)) + chunk_type + payload + struct.pack(">I", crc)
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(png[:ihdr_end] + phys_chunk + png[ihdr_end:])


def render_target_board(target: TargetDefinition, pixels_per_mm: float = 10.0, quiet_zone_m: float = 0.012) -> RenderedBoard:
    """Render a planar target. Target X is right and target Y is down."""

    corners_by_marker = [target.corners_in_target(marker) for marker in target.markers]
    all_corners = np.vstack(corners_by_marker)
    if not np.all(np.abs(all_corners[:, 2]) < 1e-8):
        raise ValueError("printable target generator supports planar markers at z=0")
    for marker, corners in zip(target.markers, corners_by_marker):
        if not np.all(np.abs(marker.rotation_matrix[:, 2] - np.array([0.0, 0.0, 1.0])) < 1e-7):
            raise ValueError("printable target generator supports roll_deg=0 and pitch_deg=0")

    left = float(np.min(all_corners[:, 0])) - quiet_zone_m
    right = float(np.max(all_corners[:, 0])) + quiet_zone_m
    top = float(np.min(all_corners[:, 1])) - quiet_zone_m
    bottom = float(np.max(all_corners[:, 1])) + quiet_zone_m
    width_m, height_m = right - left, bottom - top
    px_per_m = pixels_per_mm * 1000.0
    width_px = int(round(width_m * px_per_m))
    height_px = int(round(height_m * px_per_m))
    canvas = np.full((height_px, width_px, 3), 255, dtype=np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(int(getattr(cv2.aruco, target.dictionary_name)))
    marker_px = int(round(target.marker_size_m * px_per_m))

    for marker in target.markers:
        marker_image = cv2.aruco.generateImageMarker(dictionary, marker.marker_id, marker_px)
        yaw_deg = math.degrees(math.atan2(float(marker.rotation_matrix[1, 0]), float(marker.rotation_matrix[0, 0])))
        center_x = int(round((float(marker.position_m[0]) - left) * px_per_m))
        center_y = int(round((float(marker.position_m[1]) - top) * px_per_m))
        if abs(yaw_deg) > 1e-9:
            rotation = cv2.getRotationMatrix2D(((marker_px - 1) / 2.0, (marker_px - 1) / 2.0), yaw_deg, 1.0)
            marker_image = cv2.warpAffine(
                marker_image,
                rotation,
                (marker_px, marker_px),
                flags=cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_CONSTANT,
                borderValue=255,
            )
        x0 = center_x - marker_px // 2
        y0 = center_y - marker_px // 2
        if x0 < 0 or y0 < 0 or x0 + marker_px > width_px or y0 + marker_px > height_px:
            raise ValueError("marker lies outside printable board bounds")
        canvas[y0 : y0 + marker_px, x0 : x0 + marker_px] = cv2.cvtColor(marker_image, cv2.COLOR_GRAY2BGR)

    return RenderedBoard(canvas, px_per_m, left, top, width_m, height_m)


def render_checkerboard(
    inner_columns: int,
    inner_rows: int,
    square_size_m: float,
    border_quiet_m: float = 0.015,
    pixels_per_mm: float = 10.0,
) -> RenderedBoard:
    if inner_columns < 2 or inner_rows < 2 or square_size_m <= 0.0:
        raise ValueError("checkerboard dimensions and square size must be positive")
    squares_x, squares_y = inner_columns + 1, inner_rows + 1
    width_m = squares_x * square_size_m + 2.0 * border_quiet_m
    height_m = squares_y * square_size_m + 2.0 * border_quiet_m
    ppm = pixels_per_mm * 1000.0
    width_px = int(round(width_m * ppm))
    height_px = int(round(height_m * ppm))
    canvas = np.full((height_px, width_px), 255, dtype=np.uint8)
    square_px = square_size_m * ppm
    margin_px = border_quiet_m * ppm
    for row in range(squares_y):
        for column in range(squares_x):
            if (row + column) % 2 == 0:
                x0 = int(round(margin_px + column * square_px))
                x1 = int(round(margin_px + (column + 1) * square_px))
                y0 = int(round(margin_px + row * square_px))
                y1 = int(round(margin_px + (row + 1) * square_px))
                canvas[y0:y1, x0:x1] = 0
    return RenderedBoard(cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR), ppm, -border_quiet_m, -border_quiet_m, width_m, height_m)

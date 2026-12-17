"""Checkerboard detection and intrinsic calibration shared by CLI and web UI."""

from __future__ import annotations

import cv2
import numpy as np


def find_corners(gray: np.ndarray, columns: int, rows: int) -> tuple[bool, np.ndarray | None]:
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE
    found, corners = cv2.findChessboardCornersSB(gray, (columns, rows), flags=flags)
    return bool(found), (corners if found else None)


def calibrate(
    object_points: list[np.ndarray], image_points: list[np.ndarray], size: tuple[int, int]
) -> tuple[np.ndarray, np.ndarray, float]:
    ok, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
        object_points, image_points, size, None, None
    )
    if not ok:
        raise RuntimeError("calibrateCamera failed")
    squared = 0.0
    count = 0
    for obj, img, rvec, tvec in zip(object_points, image_points, rvecs, tvecs):
        projected, _ = cv2.projectPoints(obj, rvec, tvec, matrix, distortion)
        residual = projected.reshape(-1, 2) - img.reshape(-1, 2)
        squared += float(np.sum(residual * residual))
        count += len(residual)
    rms = float(np.sqrt(squared / max(count, 1)))
    return matrix, distortion, rms


def object_grid(columns: int, rows: int, square_size_m: float) -> np.ndarray:
    if columns < 2 or rows < 2 or square_size_m <= 0.0:
        raise ValueError("checkerboard columns, rows and square size must be positive")
    points = np.zeros((columns * rows, 3), dtype=np.float32)
    points[:, :2] = np.mgrid[0:columns, 0:rows].T.reshape(-1, 2) * square_size_m
    return points

"""Shared data records exchanged by detector, estimator, filter and UI."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class MarkerDetection:
    marker_id: int
    corners: np.ndarray  # shape (4, 2), TL, TR, BR, BL in pixels


@dataclass
class PoseEstimate:
    rotation_vector: np.ndarray
    translation_vector_m: np.ndarray
    rotation_matrix: np.ndarray
    translation_m: np.ndarray
    quaternion_xyzw: np.ndarray
    euler_xyz_deg: np.ndarray
    reprojection_rmse_px: float
    reprojection_max_px: float
    projected_points_px: np.ndarray
    used_marker_ids: tuple[int, ...]
    used_corner_count: int
    candidate_count: int


@dataclass
class PoseResult:
    timestamp_s: float
    valid: bool
    reason: str
    visible_marker_ids: tuple[int, ...]
    missing_marker_ids: tuple[int, ...]
    raw: PoseEstimate | None = None
    filtered: PoseEstimate | None = None

    @property
    def displayed(self) -> PoseEstimate | None:
        return self.filtered if self.filtered is not None else self.raw

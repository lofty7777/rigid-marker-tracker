"""Optional low-latency temporal smoothing of rigid poses."""

from __future__ import annotations

from dataclasses import dataclass, replace

import cv2
import numpy as np

from .geometry import (
    euler_xyz_deg_from_matrix,
    matrix_from_quaternion,
    normalize_quaternion,
    slerp,
)
from .models import PoseEstimate
from .profiling import measure


@dataclass(frozen=True)
class FilterSettings:
    enabled: bool = True
    position_alpha: float = 0.35
    rotation_alpha: float = 0.25
    reset_gap_s: float = 0.5

    def __post_init__(self) -> None:
        for name in ("position_alpha", "rotation_alpha"):
            value = getattr(self, name)
            if not 0.0 < value <= 1.0:
                raise ValueError(f"{name} must be in (0, 1]")
        if self.reset_gap_s < 0.0:
            raise ValueError("reset_gap_s must be non-negative")


class PoseStabilizer:
    """LERP translation and SLERP rotation with reset after tracking gaps."""

    def __init__(self, settings: FilterSettings) -> None:
        self.settings = settings
        self._position: np.ndarray | None = None
        self._quaternion: np.ndarray | None = None
        self._last_timestamp_s: float | None = None

    def reset(self) -> None:
        self._position = None
        self._quaternion = None
        self._last_timestamp_s = None

    def update(self, estimate: PoseEstimate, timestamp_s: float) -> PoseEstimate:
        with measure("filter.update"):
            alpha_pos = self.settings.position_alpha
            alpha_rot = self.settings.rotation_alpha
            if (
                self._position is None
                or self._quaternion is None
                or self._last_timestamp_s is None
                or timestamp_s - self._last_timestamp_s > self.settings.reset_gap_s
            ):
                position = estimate.translation_m.copy()
                quaternion = normalize_quaternion(estimate.quaternion_xyzw)
                rvec = estimate.rotation_vector.copy()
            else:
                position = alpha_pos * estimate.translation_m + (1.0 - alpha_pos) * self._position
                quaternion = slerp(self._quaternion, estimate.quaternion_xyzw, alpha_rot)
                rotation = matrix_from_quaternion(quaternion)
                rvec, _ = cv2.Rodrigues(rotation)
            self._position = position.copy()
            self._quaternion = quaternion.copy()
            self._last_timestamp_s = timestamp_s
            rotation = matrix_from_quaternion(quaternion)
            return replace(
                estimate,
                rotation_vector=np.asarray(rvec, dtype=np.float64),
                translation_vector_m=position.reshape(3, 1).copy(),
                rotation_matrix=rotation,
                translation_m=position.copy(),
                quaternion_xyzw=quaternion,
                euler_xyz_deg=euler_xyz_deg_from_matrix(rotation),
            )

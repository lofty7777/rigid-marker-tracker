"""Configuration and rigid geometry of a multi-marker tracking target."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from .geometry import rotation_from_rpy_deg


@dataclass(frozen=True)
class MarkerPlacement:
    marker_id: int
    position_m: np.ndarray
    rotation_matrix: np.ndarray


@dataclass(frozen=True)
class TargetDefinition:
    name: str
    dictionary_name: str
    marker_size_m: float
    markers: tuple[MarkerPlacement, ...]
    min_visible_markers: int = 2
    max_reproj_error_px: float = 4.0

    @property
    def marker_ids(self) -> tuple[int, ...]:
        return tuple(marker.marker_id for marker in self.markers)

    @property
    def marker_by_id(self) -> dict[int, MarkerPlacement]:
        return {marker.marker_id: marker for marker in self.markers}

    def corners_in_target(self, placement: MarkerPlacement) -> np.ndarray:
        """Return TL, TR, BR, BL in target coordinates for one marker."""

        h = self.marker_size_m / 2.0
        local = np.array(
            [[-h, -h, 0.0], [h, -h, 0.0], [h, h, 0.0], [-h, h, 0.0]],
            dtype=np.float64,
        )
        return local @ placement.rotation_matrix.T + placement.position_m

    def all_corners_in_target(self) -> np.ndarray:
        return np.vstack([self.corners_in_target(marker) for marker in self.markers])


def _finite_float(value: Any, name: str) -> float:
    number = float(value)
    if not np.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def load_target(path: str | Path) -> TargetDefinition:
    config_path = Path(path)
    with config_path.open("r", encoding="utf-8") as stream:
        raw = json.load(stream)

    name = str(raw.get("name", config_path.stem)).strip()
    if not name:
        raise ValueError("target name must not be empty")
    dictionary_name = str(raw["dictionary"]).strip()
    marker_size_m = _finite_float(raw["marker_size_m"], "marker_size_m")
    if marker_size_m <= 0.0:
        raise ValueError("marker_size_m must be positive")

    placements: list[MarkerPlacement] = []
    seen_ids: set[int] = set()
    for index, marker in enumerate(raw.get("markers", [])):
        marker_id = int(marker["id"])
        if marker_id in seen_ids:
            raise ValueError(f"duplicate marker id {marker_id}")
        seen_ids.add(marker_id)
        position = np.array(
            [
                _finite_float(marker.get("x_m", 0.0), f"markers[{index}].x_m"),
                _finite_float(marker.get("y_m", 0.0), f"markers[{index}].y_m"),
                _finite_float(marker.get("z_m", 0.0), f"markers[{index}].z_m"),
            ],
            dtype=np.float64,
        )
        rotation = rotation_from_rpy_deg(
            _finite_float(marker.get("roll_deg", 0.0), f"markers[{index}].roll_deg"),
            _finite_float(marker.get("pitch_deg", 0.0), f"markers[{index}].pitch_deg"),
            _finite_float(marker.get("yaw_deg", 0.0), f"markers[{index}].yaw_deg"),
        )
        placements.append(MarkerPlacement(marker_id, position, rotation))

    if not placements:
        raise ValueError("target must contain at least one marker")
    min_visible = int(raw.get("min_visible_markers", min(2, len(placements))))
    if not 1 <= min_visible <= len(placements):
        raise ValueError("min_visible_markers must be between 1 and the marker count")
    max_error = _finite_float(raw.get("max_reproj_error_px", 4.0), "max_reproj_error_px")
    if max_error <= 0.0:
        raise ValueError("max_reproj_error_px must be positive")

    return TargetDefinition(
        name=name,
        dictionary_name=dictionary_name,
        marker_size_m=marker_size_m,
        markers=tuple(placements),
        min_visible_markers=min_visible,
        max_reproj_error_px=max_error,
    )

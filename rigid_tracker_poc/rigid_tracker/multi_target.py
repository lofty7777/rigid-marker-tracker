"""Independent multi-rigid-body state for a single camera frame."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

import numpy as np

from .filtering import FilterSettings, PoseStabilizer
from .models import MarkerDetection, PoseResult
from .pose import RigidPoseEstimator, SolverSettings
from .targets import TargetDefinition


def validate_targets(targets: Mapping[str, TargetDefinition]) -> None:
    if not targets:
        raise ValueError("at least one target is required")
    owner: dict[int, str] = {}
    dictionaries = {target.dictionary_name for target in targets.values()}
    if len(dictionaries) != 1:
        raise ValueError("all targets in one detector frame must use the same marker dictionary")
    for key, target in targets.items():
        for marker_id in target.marker_ids:
            if marker_id in owner:
                raise ValueError(f"marker ID {marker_id} is assigned to both {owner[marker_id]} and {key}")
            owner[marker_id] = key


@dataclass
class _TargetState:
    key: str
    definition: TargetDefinition
    estimator: RigidPoseEstimator
    stabilizer: PoseStabilizer


class MultiTargetPoseTracker:
    """Route one frame's detections to independent target PnP/filter states."""

    def __init__(
        self,
        targets: Mapping[str, TargetDefinition],
        camera_matrix: np.ndarray,
        distortion_coefficients: np.ndarray,
        filter_settings: FilterSettings | None = None,
        solver_settings: SolverSettings | None = None,
    ) -> None:
        validate_targets(targets)
        self.targets = dict(targets)
        self.allowed_ids = tuple(marker_id for target in targets.values() for marker_id in target.marker_ids)
        self.filter_settings = filter_settings or FilterSettings(enabled=False)
        self.states: dict[str, _TargetState] = {}
        for key, target in targets.items():
            estimator = RigidPoseEstimator(target, camera_matrix, distortion_coefficients, solver_settings)
            stabilizer = PoseStabilizer(self.filter_settings)
            self.states[key] = _TargetState(key, target, estimator, stabilizer)

    def set_filter_enabled(self, enabled: bool) -> None:
        self.filter_settings = FilterSettings(
            enabled=enabled,
            position_alpha=self.filter_settings.position_alpha,
            rotation_alpha=self.filter_settings.rotation_alpha,
            reset_gap_s=self.filter_settings.reset_gap_s,
        )
        for state in self.states.values():
            state.stabilizer = PoseStabilizer(self.filter_settings)

    def reset(self) -> None:
        for state in self.states.values():
            state.estimator.reset_continuity()
            state.stabilizer.reset()

    def estimate(
        self,
        active_keys: list[str] | tuple[str, ...],
        detections: list[MarkerDetection],
        timestamp_s: float,
    ) -> dict[str, PoseResult]:
        by_id = {detection.marker_id: detection for detection in detections}
        results: dict[str, PoseResult] = {}
        for key in active_keys:
            if key not in self.states:
                raise ValueError(f"unknown target key {key}")
            state = self.states[key]
            target_detections = [by_id[mid] for mid in state.definition.marker_ids if mid in by_id]
            result = state.estimator.estimate(target_detections, timestamp_s)
            if result.valid and result.raw is not None:
                if self.filter_settings.enabled:
                    result.filtered = state.stabilizer.update(result.raw, timestamp_s)
                else:
                    result.filtered = result.raw
                    state.stabilizer.reset()
            else:
                result.filtered = None
            results[key] = result
        return results

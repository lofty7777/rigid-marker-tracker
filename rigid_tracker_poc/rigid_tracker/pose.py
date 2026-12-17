"""Rigid multi-marker pose estimation with all visible marker corners."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import cv2
import numpy as np

from .geometry import (
    euler_xyz_deg_from_matrix,
    quaternion_from_matrix,
    rotation_angle_deg,
    transform_points,
)
from .models import MarkerDetection, PoseEstimate, PoseResult
from .profiling import measure
from .targets import TargetDefinition


@dataclass(frozen=True)
class SolverSettings:
    prior_rotation_weight_px_per_deg: float = 0.05
    prior_translation_weight_px_per_mm: float = 0.005
    prior_max_gap_s: float = 0.5


class RigidPoseEstimator:
    """Estimate one target pose from all corners of its currently visible tags.

    Planar configurations use IPPE, which returns both possible solutions. The
    reprojection error selects the initial solution; bounded temporal continuity
    disambiguates subsequent frames. Non-coplanar configurations use SQPnP.
    """

    def __init__(
        self,
        target: TargetDefinition,
        camera_matrix: np.ndarray,
        distortion_coefficients: np.ndarray,
        settings: SolverSettings | None = None,
    ) -> None:
        self.target = target
        self.camera_matrix = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
        self.distortion = np.asarray(distortion_coefficients, dtype=np.float64).reshape(-1, 1)
        self.settings = settings or SolverSettings()
        self._marker_corners = {
            marker.marker_id: target.corners_in_target(marker).astype(np.float64) for marker in target.markers
        }
        all_points = target.all_corners_in_target()
        self._is_planar = bool(np.max(np.abs(all_points[:, 2] - np.mean(all_points[:, 2]))) < 1e-7)
        self._previous_rotation: np.ndarray | None = None
        self._previous_translation_m: np.ndarray | None = None
        self._previous_timestamp_s: float | None = None

    def reset_continuity(self) -> None:
        self._previous_rotation = None
        self._previous_translation_m = None
        self._previous_timestamp_s = None

    def estimate(
        self,
        detections: list[MarkerDetection],
        timestamp_s: float | None = None,
    ) -> PoseResult:
        timestamp_s = time.perf_counter() if timestamp_s is None else float(timestamp_s)
        detections_by_id = {detection.marker_id: detection for detection in detections}
        visible_ids = tuple(marker_id for marker_id in self.target.marker_ids if marker_id in detections_by_id)
        missing_ids = tuple(marker_id for marker_id in self.target.marker_ids if marker_id not in detections_by_id)

        if len(visible_ids) < self.target.min_visible_markers:
            return PoseResult(
                timestamp_s,
                False,
                f"need >= {self.target.min_visible_markers} visible markers, found {len(visible_ids)}",
                visible_ids,
                missing_ids,
            )

        with measure("pose.prepare"):
            object_points = np.vstack([self._marker_corners[marker_id] for marker_id in visible_ids]).astype(
                np.float64
            )
            image_points = np.vstack(
                [np.asarray(detections_by_id[marker_id].corners, dtype=np.float64).reshape(4, 2) for marker_id in visible_ids]
            )
        if object_points.shape != (len(visible_ids) * 4, 3) or image_points.shape != (len(visible_ids) * 4, 2):
            return PoseResult(timestamp_s, False, "invalid detection corner shape", visible_ids, missing_ids)

        # SQPnP is a stable primary estimate. IPPE adds the second planar
        # solution so temporal continuity can explicitly choose between the
        # two pose basins instead of silently accepting a depth flip.
        seed_candidates: list[tuple[np.ndarray, np.ndarray, int]] = []
        solver_flags = [cv2.SOLVEPNP_SQPNP]
        if self._is_planar:
            solver_flags.insert(0, cv2.SOLVEPNP_IPPE)
        errors_seen: list[str] = []
        for priority, candidate_flag in enumerate(solver_flags):
            solver_stage = "pose.sqpnp_generate" if candidate_flag == cv2.SOLVEPNP_SQPNP else "pose.ippe_generate"
            try:
                with measure(solver_stage):
                    ok, rvec_candidates, tvec_candidates, _ = cv2.solvePnPGeneric(
                        object_points,
                        image_points,
                        self.camera_matrix,
                        self.distortion,
                        flags=candidate_flag,
                    )
            except cv2.error as error:
                errors_seen.append(str(error))
                continue
            if not ok:
                continue
            for initial_rvec, initial_tvec in zip(rvec_candidates, tvec_candidates):
                rvec = np.asarray(initial_rvec, dtype=np.float64).reshape(3, 1)
                tvec = np.asarray(initial_tvec, dtype=np.float64).reshape(3, 1)
                if np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec)):
                    # Prefer SQPnP when candidates have indistinguishable
                    # reprojection error on the first frame.
                    seed_candidates.append((rvec, tvec, 0 if candidate_flag == cv2.SOLVEPNP_SQPNP else 1))
        if not seed_candidates:
            detail = f": {errors_seen[-1]}" if errors_seen else ""
            return PoseResult(timestamp_s, False, f"PnP returned no finite solution{detail}", visible_ids, missing_ids)

        candidates: list[tuple[float, float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = []
        for initial_rvec, initial_tvec, solver_priority in seed_candidates:
            rvec = initial_rvec.copy()
            tvec = initial_tvec.copy()
            try:
                lm_stage = "pose.lm_sqpnp" if solver_priority == 0 else "pose.lm_ippe"
                with measure(lm_stage):
                    rvec, tvec = cv2.solvePnPRefineLM(
                        object_points,
                        image_points,
                        self.camera_matrix,
                        self.distortion,
                        rvec,
                        tvec,
                    )
            except cv2.error:
                continue
            if not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(tvec)):
                continue
            with measure("pose.candidate_judgement"):
                rotation, _ = cv2.Rodrigues(rvec)
                translation = tvec.reshape(3)
                camera_points = transform_points(object_points, rotation, translation)
                if np.any(camera_points[:, 2] <= 1e-6):
                    continue
                try:
                    projected, _ = cv2.projectPoints(
                        object_points, rvec, tvec, self.camera_matrix, self.distortion
                    )
                except cv2.error:
                    continue
                projected = projected.reshape(-1, 2)
                errors = np.linalg.norm(projected - image_points, axis=1)
                rmse = float(np.sqrt(np.mean(errors * errors)))
                maximum = float(np.max(errors))
                score = rmse + (0.001 if solver_priority else 0.0)
                if (
                    self._previous_rotation is not None
                    and self._previous_translation_m is not None
                    and self._previous_timestamp_s is not None
                    and 0.0 <= timestamp_s - self._previous_timestamp_s <= self.settings.prior_max_gap_s
                ):
                    angle_delta = rotation_angle_deg(self._previous_rotation, rotation)
                    translation_delta_mm = float(
                        np.linalg.norm(translation - self._previous_translation_m) * 1000.0
                    )
                    score += (
                        self.settings.prior_rotation_weight_px_per_deg * angle_delta
                        + self.settings.prior_translation_weight_px_per_mm * translation_delta_mm
                    )
            candidates.append((score, rmse, rvec, tvec, rotation, projected, errors))

        # IPPE and SQPnP often converge to the same refined basin. Keep one
        # candidate in that case so candidate_count reports useful ambiguity.
        with measure("pose.candidate_dedup"):
            deduplicated: list[tuple[float, float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = []
            for candidate in sorted(candidates, key=lambda item: item[0]):
                duplicate = False
                for accepted in deduplicated:
                    angle = rotation_angle_deg(candidate[4], accepted[4])
                    trans_mm = float(np.linalg.norm(candidate[3] - accepted[3]) * 1000.0)
                    if angle < 0.05 and trans_mm < 0.05:
                        duplicate = True
                        break
                if not duplicate:
                    deduplicated.append(candidate)
        candidates = deduplicated

        if not candidates:
            return PoseResult(timestamp_s, False, "no finite PnP solution with positive depth", visible_ids, missing_ids)

        candidates.sort(key=lambda item: item[0])
        _, rmse, rvec, tvec, rotation, projected, errors = candidates[0]
        maximum = float(np.max(errors))
        if rmse > self.target.max_reproj_error_px:
            return PoseResult(
                timestamp_s,
                False,
                f"reprojection RMSE {rmse:.2f}px exceeds {self.target.max_reproj_error_px:.2f}px",
                visible_ids,
                missing_ids,
            )

        with measure("pose.result_fields"):
            translation = tvec.reshape(3).copy()
            quaternion = quaternion_from_matrix(rotation)
            euler = euler_xyz_deg_from_matrix(rotation)
            raw = PoseEstimate(
                rotation_vector=rvec.reshape(3, 1).copy(),
                translation_vector_m=tvec.reshape(3, 1).copy(),
                rotation_matrix=np.asarray(rotation, dtype=np.float64),
                translation_m=translation,
                quaternion_xyzw=quaternion,
                euler_xyz_deg=euler,
                reprojection_rmse_px=rmse,
                reprojection_max_px=maximum,
                projected_points_px=projected,
                used_marker_ids=visible_ids,
                used_corner_count=int(len(image_points)),
                candidate_count=len(candidates),
            )
        self._previous_rotation = np.asarray(rotation, dtype=np.float64).copy()
        self._previous_translation_m = translation.copy()
        self._previous_timestamp_s = timestamp_s
        return PoseResult(timestamp_s, True, "ok", visible_ids, missing_ids, raw=raw, filtered=raw)

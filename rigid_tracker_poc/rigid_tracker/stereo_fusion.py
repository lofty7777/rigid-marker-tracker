"""Joint pose estimation and raw-output stability statistics for two cameras."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Sequence

import cv2
import numpy as np

from .geometry import euler_xyz_deg_from_matrix, normalize_quaternion, quaternion_from_matrix, transform_points
from .models import MarkerDetection
from .targets import TargetDefinition


@dataclass(frozen=True)
class JointPose:
    rotation_matrix: np.ndarray
    translation_m: np.ndarray
    quaternion_xyzw: np.ndarray
    euler_xyz_deg: np.ndarray
    reprojection_rmse_px: float
    reprojection_max_px: float
    cam1_rmse_px: float
    cam2_rmse_px: float
    cam1_corners: int
    cam2_corners: int
    iterations: int


class JointBoardPoseSolver:
    """Refine one board pose from the image corners of both calibrated cameras.

    World coordinates are Camera 1 optical coordinates. Camera 2 is related by
    ``p_cam2 = R12 @ p_world + t12``. A small damped Gauss-Newton solve
    minimizes the pixel residuals from both views without averaging two poses.
    """

    def __init__(
        self,
        target: TargetDefinition,
        camera_matrix1: np.ndarray,
        distortion1: np.ndarray,
        camera_matrix2: np.ndarray,
        distortion2: np.ndarray,
        rotation12: np.ndarray,
        translation12_m: np.ndarray,
    ) -> None:
        self.target = target
        self.k1 = np.asarray(camera_matrix1, dtype=np.float64).reshape(3, 3)
        self.d1 = np.asarray(distortion1, dtype=np.float64).reshape(-1, 1)
        self.k2 = np.asarray(camera_matrix2, dtype=np.float64).reshape(3, 3)
        self.d2 = np.asarray(distortion2, dtype=np.float64).reshape(-1, 1)
        self.r12 = np.asarray(rotation12, dtype=np.float64).reshape(3, 3)
        self.t12 = np.asarray(translation12_m, dtype=np.float64).reshape(3)
        self._marker_corners = {
            marker.marker_id: target.corners_in_target(marker).astype(np.float64)
            for marker in target.markers
        }

    def _points(
        self, detections: Iterable[MarkerDetection]
    ) -> tuple[np.ndarray, np.ndarray] | None:
        by_id = {int(detection.marker_id): detection for detection in detections}
        visible = [marker_id for marker_id in self.target.marker_ids if marker_id in by_id]
        if len(visible) < self.target.min_visible_markers:
            return None
        object_points = np.vstack([self._marker_corners[marker_id] for marker_id in visible])
        image_points = np.vstack(
            [np.asarray(by_id[marker_id].corners, dtype=np.float64).reshape(4, 2) for marker_id in visible]
        )
        return object_points, image_points

    def _project(
        self, params: np.ndarray, object_points: np.ndarray, split: int
    ) -> tuple[np.ndarray, np.ndarray]:
        rotation, _ = cv2.Rodrigues(params[:3].reshape(3, 1))
        translation = params[3:6].reshape(3)
        projected1, _ = cv2.projectPoints(
            object_points, params[:3].reshape(3, 1), translation.reshape(3, 1), self.k1, self.d1
        )
        rotation2 = self.r12 @ rotation
        rvec2, _ = cv2.Rodrigues(rotation2)
        translation2 = self.r12 @ translation + self.t12
        projected2, _ = cv2.projectPoints(
            object_points, rvec2, translation2.reshape(3, 1), self.k2, self.d2
        )
        return projected1.reshape(-1, 2)[:split], projected2.reshape(-1, 2)[split:]

    @staticmethod
    def _initial_parameters(rotation: np.ndarray, translation_m: np.ndarray) -> np.ndarray | None:
        try:
            rvec, _ = cv2.Rodrigues(np.asarray(rotation, dtype=np.float64).reshape(3, 3))
        except cv2.error:
            return None
        params = np.concatenate([rvec.reshape(3), np.asarray(translation_m, dtype=np.float64).reshape(3)])
        return params if np.all(np.isfinite(params)) else None

    @staticmethod
    def _row_jacobian(
        function: object, params: np.ndarray, baseline: np.ndarray, steps: tuple[float, ...]
    ) -> np.ndarray:
        matrix = np.empty((baseline.size, params.size), dtype=np.float64)
        for column, step in enumerate(steps):
            shifted = params.copy()
            shifted[column] += step
            matrix[:, column] = (function(shifted) - baseline) / step
        return matrix

    def solve(
        self,
        detections1: Sequence[MarkerDetection],
        detections2: Sequence[MarkerDetection],
        initial_world_poses: Sequence[tuple[np.ndarray, np.ndarray]],
        max_iterations: int = 30,
    ) -> JointPose | None:
        first = self._points(detections1)
        second = self._points(detections2)
        if first is None or second is None:
            return None
        object1, image1 = first
        object2, image2 = second
        object_points = np.vstack([object1, object2])
        image_points = np.vstack([image1, image2])
        split = len(image1)

        def residual(params: np.ndarray) -> np.ndarray:
            projected1, projected2 = self._project(params, object_points, split)
            return (np.vstack([projected1, projected2]) - image_points).reshape(-1)

        steps = (1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6)
        solutions: list[tuple[float, np.ndarray, int]] = []
        seen: list[np.ndarray] = []
        for rotation, translation in initial_world_poses:
            params = self._initial_parameters(rotation, translation)
            if params is None or any(np.linalg.norm(params - old) < 1e-6 for old in seen):
                continue
            seen.append(params.copy())
            errors = residual(params)
            cost = float(errors @ errors)
            damping = 1e-3
            iterations = 0
            for iterations in range(1, max_iterations + 1):
                jacobian = self._row_jacobian(residual, params, errors, steps)
                normal = jacobian.T @ jacobian
                gradient = jacobian.T @ errors
                diagonal = np.maximum(np.diag(normal), 1e-9)
                try:
                    delta = np.linalg.solve(normal + damping * np.diag(diagonal), -gradient)
                except np.linalg.LinAlgError:
                    break
                candidate = params + delta
                candidate_errors = residual(candidate)
                candidate_cost = float(candidate_errors @ candidate_errors)
                if np.isfinite(candidate_cost) and candidate_cost < cost:
                    improvement = cost - candidate_cost
                    params, errors, cost = candidate, candidate_errors, candidate_cost
                    damping = max(damping / 3.0, 1e-9)
                    if np.linalg.norm(delta) < 1e-8 or improvement < 1e-10:
                        break
                else:
                    damping = min(damping * 8.0, 1e10)
            solutions.append((cost, params.copy(), iterations))
        if not solutions:
            return None

        _, params, iterations = min(solutions, key=lambda item: item[0])
        rotation, _ = cv2.Rodrigues(params[:3].reshape(3, 1))
        translation = params[3:6].reshape(3)
        if not np.all(np.isfinite(rotation)) or not np.all(np.isfinite(translation)):
            return None
        projected1, projected2 = self._project(params, object_points, split)
        errors1 = np.linalg.norm(projected1 - image1, axis=1)
        errors2 = np.linalg.norm(projected2 - image2, axis=1)
        errors = np.concatenate([errors1, errors2])
        rmse = float(np.sqrt(np.mean(errors * errors)))
        if rmse > self.target.max_reproj_error_px:
            return None
        camera_points1 = transform_points(object1, rotation, translation)
        rotation2 = self.r12 @ rotation
        translation2 = self.r12 @ translation + self.t12
        camera_points2 = transform_points(object2, rotation2, translation2)
        if np.any(camera_points1[:, 2] <= 0.0) or np.any(camera_points2[:, 2] <= 0.0):
            return None
        return JointPose(
            rotation_matrix=np.asarray(rotation, dtype=np.float64),
            translation_m=translation.copy(),
            quaternion_xyzw=quaternion_from_matrix(rotation),
            euler_xyz_deg=euler_xyz_deg_from_matrix(rotation),
            reprojection_rmse_px=rmse,
            reprojection_max_px=float(np.max(errors)),
            cam1_rmse_px=float(np.sqrt(np.mean(errors1 * errors1))),
            cam2_rmse_px=float(np.sqrt(np.mean(errors2 * errors2))),
            cam1_corners=int(len(image1)),
            cam2_corners=int(len(image2)),
            iterations=int(iterations),
        )


def summarize_raw_stability(
    samples: Sequence[tuple[np.ndarray, np.ndarray]],
    trajectory_limit: int = 140,
) -> dict[str, object]:
    """Summarize raw position and rotation scatter. This is precision, not truth error."""

    count = len(samples)
    if count == 0:
        return {"samples": 0, "trajectory_m": []}
    positions = np.vstack([np.asarray(sample[0], dtype=np.float64).reshape(3) for sample in samples])
    mean_position = positions.mean(axis=0)
    trajectory = positions[-trajectory_limit:]
    result: dict[str, object] = {
        "samples": count,
        "mean_position_m": mean_position.tolist(),
        "trajectory_m": trajectory.tolist(),
    }
    if count < 2:
        return result
    standard_deviation = positions.std(axis=0, ddof=1)
    result.update(
        {
            "position_std_mm": (standard_deviation * 1000.0).tolist(),
            "jitter_3d_mm": float(np.linalg.norm(standard_deviation) * 1000.0),
        }
    )
    quaternions: list[np.ndarray] = []
    reference: np.ndarray | None = None
    for _, raw_quaternion in samples:
        quaternion = normalize_quaternion(np.asarray(raw_quaternion, dtype=np.float64))
        if reference is None:
            reference = quaternion
        elif float(quaternion @ reference) < 0.0:
            quaternion = -quaternion
        quaternions.append(quaternion)
    mean_quaternion = normalize_quaternion(np.mean(np.vstack(quaternions), axis=0))
    angles = [
        math.degrees(2.0 * math.acos(float(np.clip(abs(quaternion @ mean_quaternion), 0.0, 1.0))))
        for quaternion in quaternions
    ]
    result["rotation_rms_deg"] = float(np.sqrt(np.mean(np.square(angles))))
    return result

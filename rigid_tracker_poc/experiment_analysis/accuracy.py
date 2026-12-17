"""Accuracy against user-supplied physical position/rotation conditions."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from .schema import PoseSeries
from .statistics import (
    quat_angle_deg,
    quat_average,
    quat_axis_angle_deg,
    quat_conjugate,
    quat_multiply,
    quat_rotation_vector_deg,
)


class AccuracyInputError(ValueError):
    pass


def _float(value: float) -> float:
    return float(value)


def _linear_fit(truth: np.ndarray, measured: np.ndarray) -> dict[str, Any]:
    truth = np.asarray(truth, dtype=np.float64)
    measured = np.asarray(measured, dtype=np.float64)
    truth_mean = float(np.mean(truth))
    measured_mean = float(np.mean(measured))
    centered_truth = truth - truth_mean
    denominator = float(np.dot(centered_truth, centered_truth))
    if denominator <= 1e-18:
        raise AccuracyInputError("truth has zero variance; a nonzero actual movement is required")
    slope = float(np.dot(centered_truth, measured - measured_mean) / denominator)
    intercept = float(measured_mean - slope * truth_mean)
    predicted = slope * truth + intercept
    residual = measured - predicted
    total = measured - measured_mean
    r2 = float(1.0 - np.dot(residual, residual) / np.dot(total, total)) if np.dot(total, total) > 1e-18 else 1.0
    return {"slope": slope, "intercept_mm": intercept, "r_squared": r2}


def _windows(series: PoseSeries, baseline_samples: int, end_samples: int) -> tuple[np.ndarray, np.ndarray]:
    rows = np.flatnonzero(series.mask)
    needed = baseline_samples + end_samples
    if len(rows) < needed:
        raise AccuracyInputError(
            f"{series.scope}: need at least {needed} valid complete poses for "
            f"{baseline_samples} baseline + {end_samples} end samples, found {len(rows)}"
        )
    return rows[:baseline_samples], rows[-end_samples:]


def position_accuracy(
    series: PoseSeries,
    axis: str,
    actual_distance_mm: float,
    baseline_samples: int,
    end_samples: int,
) -> dict[str, Any]:
    if axis not in "xyz":
        raise AccuracyInputError("position axis must be x, y or z")
    if not math.isfinite(actual_distance_mm) or abs(actual_distance_mm) < 1e-9:
        raise AccuracyInputError("actual distance must be finite and nonzero")
    if baseline_samples < 1 or end_samples < 1:
        raise AccuracyInputError("baseline/end samples must be positive")
    start_rows, end_rows = _windows(series, baseline_samples, end_samples)
    start_positions = series.positions_mm[start_rows]
    end_positions = series.positions_mm[end_rows]
    start_median = np.median(start_positions, axis=0)
    end_median = np.median(end_positions, axis=0)
    measured_displacement = end_median - start_median
    axis_index = "xyz".index(axis)
    truth_vector = np.zeros(3, dtype=np.float64)
    truth_vector[axis_index] = actual_distance_mm
    error_vector = measured_displacement - truth_vector

    # Measurement samples for regression: initial window is truth=0 on the
    # selected axis, final window is truth=actual distance. Coordinates are
    # expressed relative to the initial-window median to remove arbitrary origin.
    measured_samples = np.concatenate(
        [start_positions[:, axis_index] - start_median[axis_index], end_positions[:, axis_index] - start_median[axis_index]]
    )
    truth_samples = np.concatenate(
        [np.zeros(baseline_samples, dtype=np.float64), np.full(end_samples, actual_distance_mm, dtype=np.float64)]
    )
    sample_residual = measured_samples - truth_samples
    regression = _linear_fit(truth_samples, measured_samples)
    return {
        "scope": series.scope,
        "available": True,
        "condition": {
            "motion_axis": axis,
            "actual_signed_distance_mm": actual_distance_mm,
            "baseline_samples": baseline_samples,
            "end_samples": end_samples,
            "truth_model": "initial window = 0 mm; final window = actual signed distance on selected axis",
        },
        "initial_window_rows": [int(start_rows[0]), int(start_rows[-1])],
        "final_window_rows": [int(end_rows[0]), int(end_rows[-1])],
        "initial_median_xyz_mm": start_median.tolist(),
        "final_median_xyz_mm": end_median.tolist(),
        "measured_displacement_xyz_mm": measured_displacement.tolist(),
        "truth_displacement_xyz_mm": truth_vector.tolist(),
        "axis_error_mm": {name: _float(error_vector[index]) for index, name in enumerate("xyz")},
        "vector_mae_mm": _float(np.mean(np.abs(error_vector))),
        "vector_rmse_mm": _float(np.sqrt(np.mean(error_vector * error_vector))),
        "vector_max_abs_error_mm": _float(np.max(np.abs(error_vector))),
        "window_sample_error": {
            "mae_mm": _float(np.mean(np.abs(sample_residual))),
            "rmse_mm": _float(np.sqrt(np.mean(sample_residual * sample_residual))),
            "max_abs_mm": _float(np.max(np.abs(sample_residual))),
        },
        "linear_fit": regression,
    }


def _relative_quaternion(start: np.ndarray, end: np.ndarray, frame: str) -> np.ndarray:
    if frame == "target":
        return quat_multiply(quat_conjugate(start), end)
    if frame == "camera":
        return quat_multiply(end, quat_conjugate(start))
    raise AccuracyInputError("rotation frame must be target or camera")


def rotation_accuracy(
    series: PoseSeries,
    axis: str,
    actual_rotation_deg: float,
    rotation_frame: str,
    baseline_samples: int,
    end_samples: int,
) -> dict[str, Any]:
    if axis not in "xyz":
        raise AccuracyInputError("rotation axis must be x, y or z")
    if not math.isfinite(actual_rotation_deg):
        raise AccuracyInputError("actual rotation must be finite")
    if baseline_samples < 1 or end_samples < 1:
        raise AccuracyInputError("baseline/end samples must be positive")
    start_rows, end_rows = _windows(series, baseline_samples, end_samples)
    start_q = quat_average(series.quaternions_xyzw[start_rows])
    end_q = quat_average(series.quaternions_xyzw[end_rows])
    measured_relative_q = _relative_quaternion(start_q, end_q, rotation_frame)
    truth_q = quat_axis_angle_deg(axis, actual_rotation_deg)
    error_q = quat_multiply(quat_conjugate(truth_q), measured_relative_q)
    angular_error = quat_angle_deg(truth_q, measured_relative_q)
    error_vector = quat_rotation_vector_deg(error_q)
    measured_vector = quat_rotation_vector_deg(measured_relative_q)
    axis_vector = np.zeros(3, dtype=np.float64)
    axis_vector["xyz".index(axis)] = 1.0
    measured_signed_axis_angle = float(np.dot(measured_vector, axis_vector))
    return {
        "scope": series.scope,
        "available": True,
        "condition": {
            "rotation_axis": axis,
            "actual_signed_angle_deg": actual_rotation_deg,
            "rotation_frame": rotation_frame,
            "frame_definition": "target: conj(q_start)*q_end; camera: q_end*conj(q_start)",
            "baseline_samples": baseline_samples,
            "end_samples": end_samples,
        },
        "initial_window_rows": [int(start_rows[0]), int(start_rows[-1])],
        "final_window_rows": [int(end_rows[0]), int(end_rows[-1])],
        "initial_mean_quaternion_xyzw": start_q.tolist(),
        "final_mean_quaternion_xyzw": end_q.tolist(),
        "truth_relative_quaternion_xyzw": truth_q.tolist(),
        "measured_relative_quaternion_xyzw": measured_relative_q.tolist(),
        "angular_error_deg": _float(angular_error),
        "error_rotation_vector_deg": {name: _float(error_vector[index]) for index, name in enumerate("xyz")},
        "measured_signed_axis_angle_deg": _float(measured_signed_axis_angle),
        "signed_axis_angle_error_deg": _float(measured_signed_axis_angle - actual_rotation_deg),
        "method": "axis-angle truth quaternion and measured relative quaternion; geodesic error uses abs(dot)",
    }

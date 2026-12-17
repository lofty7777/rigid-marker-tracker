"""Stability statistics and quaternion geometry for experiment logs."""

from __future__ import annotations

import math
from typing import Any, Iterable

import numpy as np

from .schema import ExperimentData, PoseSeries


AXES = ("x", "y", "z")


def _float(value: Any) -> float | None:
    number = float(value)
    return number if math.isfinite(number) else None


def distribution(values: Iterable[float]) -> dict[str, Any]:
    array = np.asarray(list(values), dtype=np.float64)
    array = array[np.isfinite(array)]
    if array.size == 0:
        return {"count": 0, "mean": None, "std": None, "min": None, "p05": None, "median": None, "p95": None, "max": None}
    ddof = 1 if array.size > 1 else 0
    return {
        "count": int(array.size),
        "mean": _float(np.mean(array)),
        "std": _float(np.std(array, ddof=ddof)),
        "min": _float(np.min(array)),
        "p05": _float(np.percentile(array, 5)),
        "median": _float(np.median(array)),
        "p95": _float(np.percentile(array, 95)),
        "max": _float(np.max(array)),
    }


def quat_normalize(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(q))
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("invalid quaternion")
    q = q / norm
    return -q if q[3] < 0.0 else q


def quat_conjugate(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=np.float64)


def quat_multiply(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    """Hamilton product for scalar-last quaternions (x,y,z,w)."""

    x1, y1, z1, w1 = np.asarray(q1, dtype=np.float64)
    x2, y2, z2, w2 = np.asarray(q2, dtype=np.float64)
    return np.array(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ],
        dtype=np.float64,
    )


def quat_angle_deg(q1: np.ndarray, q2: np.ndarray) -> float:
    a, b = quat_normalize(q1), quat_normalize(q2)
    return math.degrees(2.0 * math.acos(float(np.clip(abs(np.dot(a, b)), 0.0, 1.0))))


def quat_rotation_vector_deg(q: np.ndarray) -> np.ndarray:
    q = quat_normalize(q)
    vector_norm = float(np.linalg.norm(q[:3]))
    if vector_norm < 1e-14:
        return np.zeros(3, dtype=np.float64)
    angle = 2.0 * math.atan2(vector_norm, float(q[3]))
    return q[:3] / vector_norm * math.degrees(angle)


def quat_axis_angle_deg(axis: str, angle_deg: float) -> np.ndarray:
    axis_vector = np.zeros(3, dtype=np.float64)
    axis_vector["xyz".index(axis)] = 1.0
    half = math.radians(angle_deg) / 2.0
    return quat_normalize(np.array([*(axis_vector * math.sin(half)), math.cos(half)], dtype=np.float64))


def quat_average(quats: np.ndarray) -> np.ndarray:
    """Markley/eigenvector mean for normalized xyzw quaternions."""

    values = np.asarray(quats, dtype=np.float64)
    if values.ndim != 2 or values.shape[0] == 0 or values.shape[1] != 4:
        raise ValueError("at least one quaternion is required")
    reference = quat_normalize(values[0])
    accumulator = np.zeros((4, 4), dtype=np.float64)
    for value in values:
        q = quat_normalize(value)
        if float(np.dot(q, reference)) < 0.0:
            q = -q
        accumulator += np.outer(q, q)
    eigenvalues, eigenvectors = np.linalg.eigh(accumulator)
    return quat_normalize(eigenvectors[:, int(np.argmax(eigenvalues))])


def position_stability(series: PoseSeries) -> dict[str, Any]:
    mask = series.mask
    positions = series.positions_mm[mask]
    if len(positions) == 0:
        return {"available": False, "samples": 0}
    mean = np.mean(positions, axis=0)
    deviations = positions - mean
    radial = np.linalg.norm(deviations, axis=1)
    axes: dict[str, Any] = {}
    for index, axis in enumerate(AXES):
        axis_values = positions[:, index]
        axis_deviation = deviations[:, index]
        axes[axis] = {
            "mean_mm": _float(mean[index]),
            "std_mm": _float(np.std(axis_values, ddof=1 if len(axis_values) > 1 else 0)),
            "max_abs_deviation_mm": _float(np.max(np.abs(axis_deviation))),
            "deviation_ci95_signed_mm": [
                _float(np.percentile(axis_deviation, 2.5)),
                _float(np.percentile(axis_deviation, 97.5)),
            ],
            "abs_deviation_p95_mm": _float(np.percentile(np.abs(axis_deviation), 95)),
        }
    return {
        "available": True,
        "samples": int(len(positions)),
        "axes": axes,
        "composite_3d_deviation": {
            "definition": "Euclidean distance from the sample-mean XYZ position",
            "rms_mm": _float(np.sqrt(np.mean(radial * radial))),
            "mean_mm": _float(np.mean(radial)),
            "std_mm": _float(np.std(radial, ddof=1 if len(radial) > 1 else 0)),
            "p95_mm": _float(np.percentile(radial, 95)),
            "max_mm": _float(np.max(radial)),
        },
    }


def orientation_stability(series: PoseSeries) -> dict[str, Any]:
    mask = series.mask
    quats = series.quaternions_xyzw[mask]
    if len(quats) == 0:
        return {"available": False, "samples": 0}
    mean_q = quat_average(quats)
    angular = np.array([quat_angle_deg(q, mean_q) for q in quats], dtype=np.float64)
    return {
        "available": True,
        "samples": int(len(quats)),
        "mean_quaternion_xyzw": mean_q.tolist(),
        "angular_deviation_definition": "quaternion geodesic angle from intrinsic mean orientation",
        "angular_std_deg": _float(np.std(angular, ddof=1 if len(angular) > 1 else 0)),
        "angular_rms_deg": _float(np.sqrt(np.mean(angular * angular))),
        "angular_p95_deg": _float(np.percentile(angular, 95)),
        "angular_max_deg": _float(np.max(angular)),
        "angular_ci95_deg": [_float(np.percentile(angular, 2.5)), _float(np.percentile(angular, 97.5))],
    }


def pose_stability(series: PoseSeries) -> dict[str, Any]:
    return {
        "scope": series.scope,
        "position": position_stability(series),
        "orientation": orientation_stability(series),
        "units": {"position": "mm", "orientation": "deg"},
    }


def paired_filter_masks(data: ExperimentData) -> np.ndarray:
    """Rows where smoothing was enabled and both raw/filtered poses exist."""

    return data.raw.mask & data.filtered.mask


def static_filter_comparison(data: ExperimentData) -> dict[str, Any]:
    paired = paired_filter_masks(data)
    count = int(np.sum(paired))
    if count == 0:
        return {
            "available": False,
            "reason": "日志没有 filtered=1 且原始/滤波位姿都完整的帧；不能把复制到 filtered_* 列的原始值误认为滤波效果",
        }
    rows = np.flatnonzero(paired)
    raw_stats = pose_stability(data.raw.subset(rows))
    filtered_stats = pose_stability(data.filtered.subset(rows))
    raw_z = raw_stats["position"]["composite_3d_deviation"]["rms_mm"]
    filt_z = filtered_stats["position"]["composite_3d_deviation"]["rms_mm"]
    raw_a = raw_stats["orientation"]["angular_rms_deg"]
    filt_a = filtered_stats["orientation"]["angular_rms_deg"]
    return {
        "available": True,
        "paired_samples": count,
        "raw": raw_stats,
        "filtered": filtered_stats,
        "improvement": {
            "composite_position_rms_reduction_percent": None if not raw_z or raw_z <= 0 else _float((1.0 - filt_z / raw_z) * 100.0),
            "angular_rms_reduction_percent": None if not raw_a or raw_a <= 0 else _float((1.0 - filt_a / raw_a) * 100.0),
        },
    }

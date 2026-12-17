"""Raw-vs-filtered phase lag estimated from motion signals."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from .schema import ExperimentData
from .statistics import paired_filter_masks, quat_angle_deg


def _smooth(values: np.ndarray, window: int) -> np.ndarray:
    if window <= 1 or len(values) < window:
        return np.asarray(values, dtype=np.float64)
    kernel = np.ones(window, dtype=np.float64) / window
    return np.convolve(values, kernel, mode="valid")


def _cross_correlation_lag(raw: np.ndarray, filtered: np.ndarray, dt_s: float, max_lag_frames: int) -> tuple[int, float]:
    raw_centered = raw - np.mean(raw)
    filtered_centered = filtered - np.mean(filtered)
    best_lag = 0
    best_correlation = -math.inf
    limit = min(max_lag_frames, len(raw) - 2)
    for lag in range(-limit, limit + 1):
        if lag >= 0:
            a = raw_centered[: len(raw) - lag] if lag else raw_centered
            b = filtered_centered[lag:]
        else:
            a = raw_centered[-lag:]
            b = filtered_centered[: len(filtered) + lag]
        denominator = float(np.linalg.norm(a) * np.linalg.norm(b))
        correlation = float(np.dot(a, b) / denominator) if denominator > 1e-18 else -math.inf
        if correlation > best_correlation:
            best_lag, best_correlation = lag, correlation
    return best_lag, best_correlation


def filter_phase_lag(
    data: ExperimentData,
    min_position_range_mm: float = 10.0,
    min_peak_speed_mm_s: float = 30.0,
    min_rotation_range_deg: float = 10.0,
    min_peak_angular_speed_deg_s: float = 20.0,
    max_lag_ms: float = 300.0,
) -> dict[str, Any]:
    paired = paired_filter_masks(data)
    rows = np.flatnonzero(paired)
    if len(rows) < 5:
        return {
            "available": False,
            "reason": "需要至少5个 filtered=1 且原始/滤波姿态都完整的连续有效帧",
        }
    time_abs = data.time_s[rows]
    time_s = time_abs - time_abs[0]
    dt_values = np.diff(time_abs)
    median_dt = float(np.median(dt_values))
    if not math.isfinite(median_dt) or median_dt <= 0.0:
        return {"available": False, "reason": "invalid frame interval"}
    if float(np.max(dt_values)) > 3.0 * median_dt:
        return {
            "available": False,
            "reason": "paired filtered rows contain a tracking gap larger than three median frame intervals; phase lag needs a continuous motion segment",
        }
    grid = np.arange(0.0, float(time_s[-1]) + median_dt * 0.25, median_dt)
    grid = grid[grid <= time_s[-1] + 1e-12]
    if len(grid) < 5:
        return {"available": False, "reason": "too few samples on interpolation grid"}

    raw_positions = np.column_stack([np.interp(grid, time_s, data.raw.positions_mm[rows, axis]) for axis in range(3)])
    filtered_positions = np.column_stack([np.interp(grid, time_s, data.filtered.positions_mm[rows, axis]) for axis in range(3)])
    # Zero-phase centered smoothing suppresses corner noise before estimating
    # velocity. The same kernel is applied to raw and filtered signals.
    smooth_frames = max(1, int(round(0.08 / median_dt)))
    if smooth_frames % 2 == 0:
        smooth_frames += 1
    max_lag_frames = min(int(round(max_lag_ms / 1000.0 / median_dt)), max(1, len(grid) // 4))

    position_axes: dict[str, Any] = {}
    for index, axis in enumerate("xyz"):
        raw_smooth = _smooth(raw_positions[:, index], smooth_frames)
        filtered_smooth = _smooth(filtered_positions[:, index], smooth_frames)
        raw_velocity = np.gradient(raw_smooth, median_dt)
        filtered_velocity = np.gradient(filtered_smooth, median_dt)
        raw_range = float(np.ptp(raw_smooth))
        raw_peak = float(np.max(np.abs(raw_velocity)))
        applicable = raw_range >= min_position_range_mm and raw_peak >= min_peak_speed_mm_s
        if applicable:
            lag_frames, correlation = _cross_correlation_lag(raw_velocity, filtered_velocity, median_dt, max_lag_frames)
            position_axes[axis] = {
                "applicable": True,
                "raw_motion_range_mm": raw_range,
                "raw_peak_speed_mm_s": raw_peak,
                "lag_ms": lag_frames * median_dt * 1000.0,
                "normalized_correlation": correlation,
            }
        else:
            position_axes[axis] = {
                "applicable": False,
                "raw_motion_range_mm": raw_range,
                "raw_peak_speed_mm_s": raw_peak,
                "reason": "insufficient range or speed for stable lag estimation",
            }

    raw_quats = data.raw.quaternions_xyzw[rows]
    filtered_quats = data.filtered.quaternions_xyzw[rows]
    raw_path = np.concatenate([[0.0], np.cumsum([quat_angle_deg(raw_quats[i], raw_quats[i + 1]) for i in range(len(rows) - 1)])])
    filtered_path = np.concatenate([[0.0], np.cumsum([quat_angle_deg(filtered_quats[i], filtered_quats[i + 1]) for i in range(len(rows) - 1)])])
    raw_path_grid = np.interp(grid, time_s, raw_path)
    filtered_path_grid = np.interp(grid, time_s, filtered_path)
    raw_ang_smooth = _smooth(raw_path_grid, smooth_frames)
    filtered_ang_smooth = _smooth(filtered_path_grid, smooth_frames)
    raw_ang_speed = np.gradient(raw_ang_smooth, median_dt)
    filtered_ang_speed = np.gradient(filtered_ang_smooth, median_dt)
    rotation_range = float(raw_path[-1])
    rotation_peak = float(np.max(raw_ang_speed))
    if len(raw_ang_speed) >= 3 and rotation_range >= min_rotation_range_deg and rotation_peak >= min_peak_angular_speed_deg_s:
        lag_frames, correlation = _cross_correlation_lag(raw_ang_speed, filtered_ang_speed, median_dt, max_lag_frames)
        rotation_lag: dict[str, Any] = {
            "applicable": True,
            "raw_rotation_path_deg": rotation_range,
            "raw_peak_angular_speed_deg_s": rotation_peak,
            "lag_ms": lag_frames * median_dt * 1000.0,
            "normalized_correlation": correlation,
        }
    else:
        rotation_lag = {
            "applicable": False,
            "raw_rotation_path_deg": rotation_range,
            "raw_peak_angular_speed_deg_s": rotation_peak,
            "reason": "insufficient rotation range or angular speed for stable lag estimation",
        }

    return {
        "available": True,
        "definition": "Cross-correlation of smoothed velocity/angular-speed signals; positive lag means filtered output occurs later than raw",
        "paired_rows": len(rows),
        "median_frame_interval_ms": median_dt * 1000.0,
        "velocity_smoothing_ms": (smooth_frames - 1) * median_dt * 1000.0,
        "search_max_lag_ms": max_lag_ms,
        "thresholds": {
            "min_position_range_mm": min_position_range_mm,
            "min_peak_speed_mm_s": min_peak_speed_mm_s,
            "min_rotation_range_deg": min_rotation_range_deg,
            "min_peak_angular_speed_deg_s": min_peak_angular_speed_deg_s,
        },
        "position_axes": position_axes,
        "rotation": rotation_lag,
        "caveat": "Cross-correlation estimates relative output delay from these samples; it is not clock-synchronized glass-to-glass latency",
    }

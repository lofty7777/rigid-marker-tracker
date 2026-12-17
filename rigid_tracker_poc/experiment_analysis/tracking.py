"""Tracking continuity, reprojection, visibility and timing statistics."""

from __future__ import annotations

from collections import Counter
from typing import Any

import numpy as np

from .schema import ExperimentData
from .statistics import distribution


def _runs(mask: np.ndarray) -> list[tuple[int, int]]:
    indices = np.flatnonzero(mask)
    if len(indices) == 0:
        return []
    runs: list[tuple[int, int]] = []
    start = previous = int(indices[0])
    for value in indices[1:]:
        current = int(value)
        if current != previous + 1:
            runs.append((start, previous))
            start = current
        previous = current
    runs.append((start, previous))
    return runs


def tracking_stability(data: ExperimentData, loss_threshold_s: float) -> dict[str, Any]:
    total = data.row_count
    valid_count = int(np.sum(data.valid))
    invalid_count = total - valid_count
    valid_reasons = Counter(reason for reason, valid in zip(data.reasons, data.valid) if valid)
    invalid_reasons = Counter(reason or "(empty reason)" for reason, valid in zip(data.reasons, data.valid) if not valid)

    visible_all = Counter(int(value) for value in data.visible_counts)
    visible_valid = Counter(int(value) for value in data.visible_counts[data.valid])
    dt = np.diff(data.time_s)
    fps_values = 1.0 / dt if len(dt) else np.array([], dtype=np.float64)
    mean_fps = (total - 1) / (data.time_s[-1] - data.time_s[0]) if total > 1 and data.time_s[-1] > data.time_s[0] else None

    episodes: list[dict[str, Any]] = []
    for first, last in _runs(~data.valid):
        previous_rows = np.flatnonzero(data.valid[:first])
        following_rows = np.flatnonzero(data.valid[last + 1 :]) + last + 1
        previous_valid = int(previous_rows[-1]) if len(previous_rows) else None
        next_valid = int(following_rows[0]) if len(following_rows) else None
        recovered = next_valid is not None
        if previous_valid is not None and next_valid is not None:
            gap_s = float(data.time_s[next_valid] - data.time_s[previous_valid])
        elif previous_valid is not None:
            gap_s = float(data.time_s[last] - data.time_s[previous_valid])
        elif next_valid is not None:
            gap_s = float(data.time_s[next_valid] - data.time_s[first])
        else:
            gap_s = float(data.time_s[last] - data.time_s[first])
        episodes.append(
            {
                "first_invalid_row": first,
                "last_invalid_row": last,
                "invalid_frames": last - first + 1,
                "first_invalid_time_s": float(data.relative_time_s[first]),
                "last_invalid_time_s": float(data.relative_time_s[last]),
                "tracking_gap_s": gap_s,
                "recovered": recovered,
                "next_valid_row": next_valid,
                "previous_valid_row": previous_valid,
                "recovery_time_from_first_invalid_s": None
                if next_valid is None
                else float(data.time_s[next_valid] - data.time_s[first]),
                "reasons": dict(Counter(data.reasons[first : last + 1])),
            }
        )
    long_episodes = [episode for episode in episodes if episode["tracking_gap_s"] >= loss_threshold_s]
    return {
        "frame_counts": {
            "total_rows": total,
            "valid_rows": valid_count,
            "valid_pose_frames": int(np.sum(data.raw.mask)),
            "invalid_frames": invalid_count,
            "valid_ratio": float(valid_count / total) if total else None,
            "valid_percent": float(100.0 * valid_count / total) if total else None,
        },
        "reasons": {"valid": dict(valid_reasons), "invalid": dict(invalid_reasons)},
        "reprojection_px": {
            "caveat": "Pixel reprojection residual measures geometric fit in images, not true 3-D position error",
            "raw_rmse": distribution(data.reprojection_rmse_px[data.raw.mask]),
            "raw_max": distribution(data.reprojection_max_px[data.raw.mask]),
        },
        "visible_marker_count_distribution": {
            "all_frames": {str(key): int(visible_all[key]) for key in sorted(visible_all)},
            "valid_frames": {str(key): int(visible_valid[key]) for key in sorted(visible_valid)},
        },
        "timing": {
            "fps_source": "derived as 1/diff(time_s); actual CSV has time_s and no independent FPS column",
            "mean_processed_fps_from_total_span": mean_fps,
            "frame_interval_s": distribution(dt),
            "derived_instantaneous_fps": distribution(fps_values),
        },
        "loss_and_recovery": {
            "loss_threshold_s": loss_threshold_s,
            "invalid_episode_count": len(episodes),
            "recovered_episode_count": sum(1 for episode in episodes if episode["recovered"]),
            "unrecovered_at_end_count": sum(1 for episode in episodes if not episode["recovered"]),
            "long_loss_count": len(long_episodes),
            "long_loss_total_gap_s": float(sum(episode["tracking_gap_s"] for episode in long_episodes)),
            "longest_gap_s": max((episode["tracking_gap_s"] for episode in episodes), default=0.0),
            "episodes": episodes,
        },
    }

"""CSV recording of both raw and filtered poses for validation."""

from __future__ import annotations

import csv
from pathlib import Path
from typing import TextIO

from .models import PoseEstimate, PoseResult


CSV_COLUMNS = [
    "time_s",
    "valid",
    "reason",
    "visible_ids",
    "used_ids",
    "corner_count",
    "filtered",
    "raw_x_m",
    "raw_y_m",
    "raw_z_m",
    "raw_qx",
    "raw_qy",
    "raw_qz",
    "raw_qw",
    "raw_roll_deg",
    "raw_pitch_deg",
    "raw_yaw_deg",
    "raw_reproj_rmse_px",
    "raw_reproj_max_px",
    "filtered_x_m",
    "filtered_y_m",
    "filtered_z_m",
    "filtered_qx",
    "filtered_qy",
    "filtered_qz",
    "filtered_qw",
    "filtered_roll_deg",
    "filtered_pitch_deg",
    "filtered_yaw_deg",
]


def _pose_fields(prefix: str, pose: PoseEstimate | None) -> list[object]:
    if pose is None:
        return [""] * 12
    values = [
        *pose.translation_m,
        *pose.quaternion_xyzw,
        *pose.euler_xyz_deg,
        pose.reprojection_rmse_px,
        pose.reprojection_max_px,
    ]
    return [float(value) for value in values]


class CsvPoseLogger:
    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._stream: TextIO | None = None
        self._writer: csv.writer | None = None

    def open(self) -> None:
        self._stream = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._stream)
        self._writer.writerow(CSV_COLUMNS)

    def write(self, result: PoseResult, filter_enabled: bool) -> None:
        if self._writer is None or self._stream is None:
            return
        row: list[object] = [
            result.timestamp_s,
            int(result.valid),
            result.reason,
            " ".join(map(str, result.visible_marker_ids)),
            " ".join(map(str, result.raw.used_marker_ids)) if result.raw else "",
            result.raw.used_corner_count if result.raw else 0,
            int(filter_enabled),
        ]
        row.extend(_pose_fields("raw", result.raw))
        row.extend(_pose_fields("filtered", result.filtered))
        self._writer.writerow(row)
        self._stream.flush()

    def close(self) -> None:
        if self._stream is not None:
            self._stream.close()
        self._stream = None
        self._writer = None

    def __enter__(self) -> "CsvPoseLogger":
        self.open()
        return self

    def __exit__(self, *_: object) -> None:
        self.close()


def multi_target_columns(target_keys: tuple[str, ...]) -> list[str]:
    columns = ["time_s", "detected_ids", "filter_enabled"]
    for key in target_keys:
        prefix = key.lower()
        columns.extend([f"{prefix}_valid", f"{prefix}_reason", f"{prefix}_visible_ids", f"{prefix}_used_ids", f"{prefix}_corner_count"])
        columns.extend(
            f"{prefix}_raw_{name}"
            for name in (
                "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw", "roll_deg", "pitch_deg", "yaw_deg"
            )
        )
        columns.extend([f"{prefix}_raw_reproj_rmse_px", f"{prefix}_raw_reproj_max_px"])
        columns.extend(
            f"{prefix}_filtered_{name}"
            for name in (
                "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw", "roll_deg", "pitch_deg", "yaw_deg"
            )
        )
    return columns


class MultiTargetCsvLogger:
    """One row per camera frame, independently recording every configured target."""

    def __init__(self, path: str | Path, target_keys: tuple[str, ...]) -> None:
        self.path = Path(path)
        self.target_keys = target_keys
        self.columns = multi_target_columns(target_keys)
        self._stream: TextIO | None = None
        self._writer: csv.writer | None = None

    def open(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._stream = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._stream)
        self._writer.writerow(self.columns)

    def write(self, timestamp_s: float, detected_ids: tuple[int, ...], results: dict, filter_enabled: bool) -> None:
        if self._writer is None or self._stream is None:
            return
        row: list[object] = [timestamp_s, " ".join(map(str, sorted(detected_ids))), int(filter_enabled)]
        for key in self.target_keys:
            result = results.get(key)
            if result is None:
                row.extend([0, "target_not_active", "", "", 0])
                row.extend([""] * 22)
                continue
            row.extend(
                [
                    int(result.valid),
                    result.reason,
                    " ".join(map(str, result.visible_marker_ids)),
                    " ".join(map(str, result.raw.used_marker_ids)) if result.raw else "",
                    result.raw.used_corner_count if result.raw else 0,
                ]
            )
            if result.raw is not None:
                row.extend(
                    [
                        *result.raw.translation_m,
                        *result.raw.quaternion_xyzw,
                        *result.raw.euler_xyz_deg,
                        result.raw.reprojection_rmse_px,
                        result.raw.reprojection_max_px,
                    ]
                )
            else:
                row.extend([""] * 12)
            if result.filtered is not None:
                row.extend(
                    [
                        *result.filtered.translation_m,
                        *result.filtered.quaternion_xyzw,
                        *result.filtered.euler_xyz_deg,
                    ]
                )
            else:
                row.extend([""] * 10)
        self._writer.writerow(row)
        self._stream.flush()

    def close(self) -> None:
        if self._stream is not None:
            self._stream.close()
        self._stream = None
        self._writer = None

    def __enter__(self) -> "MultiTargetCsvLogger":
        self.open()
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

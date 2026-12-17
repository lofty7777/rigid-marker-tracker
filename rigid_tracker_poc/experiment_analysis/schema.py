"""Validate and load the real CSV schema without importing core tracking code."""

from __future__ import annotations

import csv
import hashlib
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


# These names are the schema emitted by rigid_tracker/logging_io.py at the time
# this tool was written. Loading is by name; column position is never assumed.
BASE_COLUMNS = (
    "time_s",
    "valid",
    "reason",
    "visible_ids",
    "used_ids",
    "corner_count",
    "filtered",
)
POSE_SUFFIXES = (
    "x_m",
    "y_m",
    "z_m",
    "qx",
    "qy",
    "qz",
    "qw",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
)
EXPECTED_COLUMNS = (
    BASE_COLUMNS
    + tuple(f"raw_{name}" for name in POSE_SUFFIXES)
    + ("raw_reproj_rmse_px", "raw_reproj_max_px")
    + tuple(f"filtered_{name}" for name in POSE_SUFFIXES)
)


class SchemaError(ValueError):
    pass


@dataclass
class PoseSeries:
    scope: str
    positions_mm: np.ndarray  # rows x 3, NaN when unavailable
    quaternions_xyzw: np.ndarray  # rows x 4, normalized when available
    rpy_deg: np.ndarray  # rows x 3, retained for plots only
    mask: np.ndarray  # rows, True when this pose is valid and complete

    def subset(self, rows: np.ndarray) -> "PoseSeries":
        return PoseSeries(
            self.scope,
            self.positions_mm[rows].copy(),
            self.quaternions_xyzw[rows].copy(),
            self.rpy_deg[rows].copy(),
            self.mask[rows].copy(),
        )


@dataclass
class ExperimentData:
    path: Path
    sha256: str
    columns: tuple[str, ...]
    row_count: int
    time_s: np.ndarray
    relative_time_s: np.ndarray
    valid: np.ndarray
    reasons: list[str]
    visible_ids: list[tuple[int, ...]]
    visible_counts: np.ndarray
    used_ids: list[tuple[int, ...]]
    corner_counts: np.ndarray
    filter_flags: np.ndarray
    raw: PoseSeries
    filtered: PoseSeries
    reprojection_rmse_px: np.ndarray
    reprojection_max_px: np.ndarray
    warnings: list[str] = field(default_factory=list)


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _parse_float(value: str | None) -> float:
    if value is None or value.strip() == "":
        return math.nan
    try:
        return float(value)
    except ValueError:
        return math.nan


def _parse_int(value: str | None, name: str, row_number: int) -> int:
    try:
        return int(float(value or ""))
    except ValueError as error:
        raise SchemaError(f"row {row_number}: {name} must be an integer, got {value!r}") from error


def _id_tuple(value: str | None) -> tuple[int, ...]:
    output: list[int] = []
    for token in (value or "").replace(",", " ").split():
        try:
            output.append(int(token))
        except ValueError:
            continue
    return tuple(output)


def _pose_matrix(rows: list[dict[str, str]], prefix: str, suffixes: tuple[str, ...]) -> np.ndarray:
    return np.array(
        [[_parse_float(row.get(f"{prefix}_{suffix}")) for suffix in suffixes] for row in rows],
        dtype=np.float64,
    )


def load_experiment_csv(path: str | Path) -> ExperimentData:
    """Read a pose CSV without modifying it and return typed, validated arrays."""

    source = Path(path).resolve()
    if not source.is_file():
        raise SchemaError(f"CSV does not exist: {source}")
    checksum_before = file_sha256(source)
    with source.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        columns = tuple(reader.fieldnames or ())
        missing = [name for name in EXPECTED_COLUMNS if name not in columns]
        if missing:
            raise SchemaError("CSV is missing required columns: " + ", ".join(missing))
        rows = list(reader)
    if checksum_before != file_sha256(source):
        raise SchemaError("source CSV changed while it was being read")
    if not rows:
        raise SchemaError("CSV contains a header but no data rows")

    warnings: list[str] = []
    extra = [name for name in columns if name not in EXPECTED_COLUMNS]
    if extra:
        warnings.append("额外列已忽略: " + ", ".join(extra))
    known_time = ("fps", "frame_fps", "fps_value")
    if not any(name in columns for name in known_time):
        warnings.append("实际 schema 没有独立 FPS 字段；FPS 由 time_s 差分推导")

    time_s = np.array([_parse_float(row.get("time_s")) for row in rows], dtype=np.float64)
    if not np.all(np.isfinite(time_s)):
        raise SchemaError("time_s contains empty or non-finite values")
    if len(time_s) > 1 and np.any(np.diff(time_s) <= 0.0):
        raise SchemaError("time_s must increase strictly between rows")
    relative = (time_s - time_s[0]) / (time_s[-1] - time_s[0]) if len(time_s) > 1 and time_s[-1] > time_s[0] else time_s * 0.0

    valid = np.zeros(len(rows), dtype=bool)
    reasons: list[str] = []
    visible_ids: list[tuple[int, ...]] = []
    used_ids: list[tuple[int, ...]] = []
    corner_counts = np.zeros(len(rows), dtype=np.int32)
    filter_flags = np.zeros(len(rows), dtype=np.int32)
    for index, row in enumerate(rows):
        row_number = index + 2  # human-readable CSV line, including header
        flag = _parse_int(row.get("valid"), "valid", row_number)
        if flag not in (0, 1):
            raise SchemaError(f"row {row_number}: valid must be 0 or 1")
        filter_flag = _parse_int(row.get("filtered"), "filtered", row_number)
        if filter_flag not in (0, 1):
            raise SchemaError(f"row {row_number}: filtered must be 0 or 1")
        valid[index] = bool(flag)
        filter_flags[index] = filter_flag
        reasons.append((row.get("reason") or "").strip())
        visible_ids.append(_id_tuple(row.get("visible_ids")))
        used_ids.append(_id_tuple(row.get("used_ids")))
        corners = _parse_float(row.get("corner_count"))
        corner_counts[index] = int(corners) if math.isfinite(corners) else 0
    visible_counts = np.array([len(ids) for ids in visible_ids], dtype=np.int32)

    raw_values = _pose_matrix(rows, "raw", POSE_SUFFIXES)
    filtered_values = _pose_matrix(rows, "filtered", POSE_SUFFIXES)
    reproj_rmse = np.array([_parse_float(row.get("raw_reproj_rmse_px")) for row in rows])
    reproj_max = np.array([_parse_float(row.get("raw_reproj_max_px")) for row in rows])

    def build_series(scope: str, values: np.ndarray, require_filter_flag: bool) -> PoseSeries:
        positions = values[:, 0:3].copy() * 1000.0  # schema stores metres; report uses mm
        quats = values[:, 3:7].copy()
        rpy = values[:, 7:10].copy()
        norms = np.linalg.norm(quats, axis=1)
        finite = np.all(np.isfinite(positions), axis=1) & np.all(np.isfinite(quats), axis=1) & np.isfinite(norms) & (norms > 1e-12)
        complete = np.all(np.isfinite(rpy), axis=1)
        eligible = valid & finite
        if require_filter_flag:
            eligible &= filter_flags == 1
        if np.any(valid & ~eligible):
            warnings.append(f"{scope}: {int(np.sum(valid & ~eligible))} 个 valid=1 行缺少完整位姿或滤波标志不适用，已从该序列排除")
        normalized = np.full_like(quats, np.nan)
        normalized[finite] = quats[finite] / norms[finite, None]
        # q and -q are identical. Canonical w>=0 makes dumped data and plots stable.
        finite_quats = normalized[finite]
        finite_quats[finite_quats[:, 3] < 0.0] *= -1.0
        normalized[finite] = finite_quats
        positions[~finite] = np.nan
        rpy[~finite | ~complete] = np.nan
        return PoseSeries(scope, positions, normalized, rpy, eligible)

    raw = build_series("raw", raw_values, require_filter_flag=False)
    filtered = build_series("filtered", filtered_values, require_filter_flag=True)
    checksum_after = file_sha256(source)
    if checksum_before != checksum_after:
        raise SchemaError("source CSV changed during analysis")
    return ExperimentData(
        source,
        checksum_before,
        columns,
        len(rows),
        time_s,
        relative,
        valid,
        reasons,
        visible_ids,
        visible_counts,
        used_ids,
        corner_counts,
        filter_flags,
        raw,
        filtered,
        reproj_rmse,
        reproj_max,
        warnings,
    )

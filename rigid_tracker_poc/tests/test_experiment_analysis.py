from __future__ import annotations

import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import pytest

from experiment_analysis.accuracy import AccuracyInputError, position_accuracy, rotation_accuracy
from experiment_analysis.filtering import filter_phase_lag
from experiment_analysis.report import AnalysisConfig, run_analysis
from experiment_analysis.schema import EXPECTED_COLUMNS, PoseSeries, load_experiment_csv
from experiment_analysis.statistics import (
    orientation_stability,
    position_stability,
    quat_axis_angle_deg,
    quat_conjugate,
    quat_multiply,
    quat_rotation_vector_deg,
)
from experiment_analysis.tracking import tracking_stability


def _fields(prefix: str, position_mm, quaternion_xyzw, rpy_deg=(0.0, 0.0, 0.0), rmse=0.5, maximum=0.9):
    position_mm = np.asarray(position_mm, dtype=float)
    quaternion_xyzw = np.asarray(quaternion_xyzw, dtype=float)
    values = [*(position_mm / 1000.0), *quaternion_xyzw, *rpy_deg]
    row = {f"{prefix}_{name}": float(values[index]) for index, name in enumerate(("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw", "roll_deg", "pitch_deg", "yaw_deg"))}
    if prefix == "raw":
        row.update({"raw_reproj_rmse_px": rmse, "raw_reproj_max_px": maximum})
    return row


def write_log(path: Path, rows: list[dict]) -> Path:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=EXPECTED_COLUMNS)
        writer.writeheader()
        for row in rows:
            complete = {column: "" for column in EXPECTED_COLUMNS}
            complete.update(row)
            writer.writerow(complete)
    return path


def make_row(index, *, time_s, valid=1, raw_pos=(0, 0, 600), raw_q=(0, 0, 0, 1), filtered_pos=(-5, 2, 598), filtered_q=(0, 0, 0, 1), flag=1, visible="10 11 12 13", reason="ok", rmse=0.4, maximum=0.8):
    row = {
        "time_s": time_s,
        "valid": valid,
        "reason": reason,
        "visible_ids": visible,
        "used_ids": visible if valid else "",
        "corner_count": 4 * len(visible.split()) if valid else 0,
        "filtered": flag,
    }
    if valid:
        row.update(_fields("raw", raw_pos, raw_q, rmse=rmse, maximum=maximum))
        row.update(_fields("filtered", filtered_pos, filtered_q, rmse=rmse, maximum=maximum))
    return row


def test_load_actual_schema_and_hash_unchanged(tmp_path):
    path = write_log(tmp_path / "sample.csv", [make_row(0, time_s=100.0), make_row(1, time_s=100.04, flag=0)])
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    data = load_experiment_csv(path)
    assert data.columns == EXPECTED_COLUMNS
    assert data.row_count == 2
    assert data.raw.mask.tolist() == [True, True]
    # filtered=0 rows contain copied raw values but are excluded from filtered stats.
    assert data.filtered.mask.tolist() == [True, False]
    assert np.allclose(data.raw.positions_mm[0], [0, 0, 600])
    assert np.allclose(data.filtered.positions_mm[0], [-5, 2, 598])
    assert any("没有独立 FPS" in warning for warning in data.warnings)
    assert hashlib.sha256(path.read_bytes()).hexdigest() == digest


def test_static_position_and_quaternion_statistics_use_physical_units():
    positions = np.array([[1.0, 10.0, 100.0], [2.0, 10.0, 100.0], [3.0, 10.0, 100.0]])
    quats = np.array([quat_axis_angle_deg("z", angle) for angle in (0.0, 2.0, -2.0)])
    series = PoseSeries("raw", positions, quats, np.tile([0.0, 0.0, 0.0], (3, 1)), np.ones(3, dtype=bool))
    position = position_stability(series)
    assert position["axes"]["x"]["mean_mm"] == pytest.approx(2.0)
    assert position["axes"]["x"]["std_mm"] == pytest.approx(1.0)
    assert position["axes"]["x"]["max_abs_deviation_mm"] == pytest.approx(1.0)
    assert position["axes"]["x"]["deviation_ci95_signed_mm"] == pytest.approx([-0.95, 0.95])
    assert position["axes"]["y"]["std_mm"] == pytest.approx(0.0)
    assert position["composite_3d_deviation"]["rms_mm"] == pytest.approx(math.sqrt(2.0 / 3.0))
    orientation = orientation_stability(series)
    assert orientation["angular_rms_deg"] == pytest.approx(math.sqrt(8.0 / 3.0), abs=0.03)
    assert orientation["angular_max_deg"] == pytest.approx(2.0, abs=0.02)


def test_position_accuracy_conditioned_on_known_signed_distance():
    rng = np.random.default_rng(4)
    start = np.tile([100.0, 50.0, 600.0], (10, 1))
    end = np.tile([149.5, 50.0, 600.0], (10, 1))
    positions = np.vstack([start, end]) + rng.normal(0, 0.02, (20, 3))
    series = PoseSeries("raw", positions, np.tile([0, 0, 0, 1.0], (20, 1)), np.zeros((20, 3)), np.ones(20, dtype=bool))
    result = position_accuracy(series, "x", 50.0, 10, 10)
    assert result["axis_error_mm"]["x"] == pytest.approx(-0.5, abs=0.03)
    assert result["axis_error_mm"]["y"] == pytest.approx(0.0, abs=0.03)
    assert result["vector_mae_mm"] == pytest.approx(abs(result["axis_error_mm"]["x"]) / 3.0, rel=0.1)
    assert result["linear_fit"]["slope"] == pytest.approx(0.99, abs=0.002)
    assert result["linear_fit"]["r_squared"] > 0.999
    with pytest.raises(AccuracyInputError):
        position_accuracy(series, "x", 0.0, 10, 10)


def test_rotation_accuracy_uses_relative_quaternion_not_euler_difference():
    base = quat_multiply(quat_axis_angle_deg("x", 12.0), quat_axis_angle_deg("y", -8.0))
    measured_relative = quat_axis_angle_deg("z", 19.5)
    end = quat_multiply(base, measured_relative)
    quats = np.vstack([np.tile(base, (10, 1)), np.tile(end, (10, 1))])
    series = PoseSeries("raw", np.zeros((20, 3)), quats, np.zeros((20, 3)), np.ones(20, dtype=bool))
    result = rotation_accuracy(series, "z", 20.0, "target", 10, 10)
    assert result["angular_error_deg"] == pytest.approx(0.5, abs=1e-6)
    assert result["signed_axis_angle_error_deg"] == pytest.approx(-0.5, abs=1e-6)
    assert abs(result["error_rotation_vector_deg"]["z"]) == pytest.approx(0.5, abs=1e-6)

    # In camera coordinates the actual rotation left-multiplies the base pose.
    end_camera = quat_multiply(quat_axis_angle_deg("z", 20.0), base)
    camera_series = PoseSeries("raw", np.zeros((20, 3)), np.vstack([np.tile(base, (10, 1)), np.tile(end_camera, (10, 1))]), np.zeros((20, 3)), np.ones(20, dtype=bool))
    camera_result = rotation_accuracy(camera_series, "z", 20.0, "camera", 10, 10)
    assert camera_result["angular_error_deg"] == pytest.approx(0.0, abs=1e-6)


def test_tracking_counts_loss_recovery_visibility_and_timing(tmp_path):
    times = [10.0 + 0.04 * i for i in range(16)]
    rows = []
    for i, time_s in enumerate(times):
        if i in (3, 4, 10, 11, 12, 13):
            rows.append(make_row(i, time_s=time_s, valid=0, visible="10 11", reason="markers missing"))
        else:
            rows.append(make_row(i, time_s=time_s, visible="10 11 12 13" if i % 2 == 0 else "10 11 12", rmse=0.2 + i * 0.01))
    data = load_experiment_csv(write_log(tmp_path / "tracking.csv", rows))
    result = tracking_stability(data, loss_threshold_s=0.15)
    assert result["frame_counts"]["total_rows"] == 16
    assert result["frame_counts"]["valid_rows"] == 10
    assert result["frame_counts"]["invalid_frames"] == 6
    assert result["visible_marker_count_distribution"]["all_frames"] == {"2": 6, "3": 5, "4": 5}
    assert result["timing"]["frame_interval_s"]["mean"] == pytest.approx(0.04)
    assert result["timing"]["derived_instantaneous_fps"]["mean"] == pytest.approx(25.0)
    loss = result["loss_and_recovery"]
    assert loss["invalid_episode_count"] == 2
    assert loss["recovered_episode_count"] == 2
    assert loss["long_loss_count"] == 1
    # Two invalid rows lie between valid rows i=2 and i=5: gap is three intervals.
    assert loss["episodes"][0]["tracking_gap_s"] == pytest.approx(0.12)
    assert loss["episodes"][1]["invalid_frames"] == 4
    assert loss["longest_gap_s"] == pytest.approx(0.20)


def test_filter_phase_lag_recovers_one_frame_delay(tmp_path):
    dt = 0.04
    rows = []
    angles = []
    raw_positions = []
    for i in range(100):
        t = i * dt
        x_mm = 60.0 * math.sin(2 * math.pi * 0.7 * t)
        angle = 30.0 * math.sin(2 * math.pi * 0.6 * t)
        raw_positions.append(x_mm)
        angles.append(angle)
        filtered_x = raw_positions[i - 1] if i else raw_positions[0]
        filtered_angle = angles[i - 1] if i else angles[0]
        rows.append(make_row(i, time_s=100 + t, raw_pos=(x_mm, 0, 600), filtered_pos=(filtered_x, 0, 600), raw_q=quat_axis_angle_deg("z", angle), filtered_q=quat_axis_angle_deg("z", filtered_angle), flag=1))
    data = load_experiment_csv(write_log(tmp_path / "motion.csv", rows))
    result = filter_phase_lag(data, max_lag_ms=200.0)
    assert result["available"]
    assert result["position_axes"]["x"]["applicable"]
    assert result["position_axes"]["x"]["lag_ms"] == pytest.approx(40.0, abs=2.0)
    assert result["rotation"]["applicable"]
    assert result["rotation"]["lag_ms"] == pytest.approx(40.0, abs=2.0)


def test_full_report_outputs_and_read_only_source(tmp_path):
    quats_start = [quat_axis_angle_deg("x", a) for a in (0, 2, -2, 1, -1, 0, 1, -1, 0, 0)]
    quats_end = [quat_multiply(q, quat_axis_angle_deg("z", 20.0)) for q in quats_start]
    rows = []
    for i in range(20):
        moved = i >= 10
        pos = (50.0 + 0.05 * math.sin(i), 0, 600) if moved else (0.03 * math.sin(i), 0, 600)
        filtered_pos = (50.02, 0, 600) if moved else (0, 0, 600)
        rows.append(make_row(i, time_s=200 + i * 0.04, raw_pos=pos, raw_q=quats_end[i - 10] if moved else quats_start[i], filtered_pos=filtered_pos, filtered_q=quats_end[i - 10] if moved else quats_start[i], flag=1))
    source = write_log(tmp_path / "experiment.csv", rows)
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    data = load_experiment_csv(source)
    output = tmp_path / "report"
    config = AnalysisConfig(output, experiment_type="position", condition="unit", actual_distance_mm=50.0, position_axis="x", actual_rotation_deg=20.0, rotation_axis="z", baseline_samples=10, end_samples=10)
    output_path, result = run_analysis(data, config)
    for name in ("analysis.json", "statistics_summary.csv", "report.md"):
        assert (output_path / name).is_file()
    assert len(result["outputs"]["figures"]) == 7
    for name in result["outputs"]["figures"]:
        assert (output_path / "figures" / name).read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    loaded = json.loads((output_path / "analysis.json").read_text(encoding="utf-8"))
    assert loaded["position_accuracy"]["raw"]["available"]
    assert loaded["rotation_accuracy"]["raw"]["available"]
    assert loaded["filter_effect"]["static"]["available"]
    report = (output_path / "report.md").read_text(encoding="utf-8")
    assert "不是真实三维位置误差" in report
    assert hashlib.sha256(source.read_bytes()).hexdigest() == digest


def test_report_without_truth_does_not_claim_absolute_accuracy(tmp_path):
    rows = [make_row(i, time_s=10 + i * 0.04, flag=0) for i in range(8)]
    data = load_experiment_csv(write_log(tmp_path / "no_truth.csv", rows))
    output, result = run_analysis(data, AnalysisConfig(tmp_path / "out", experiment_type="static"))
    assert result["position_accuracy"] is None
    assert result["rotation_accuracy"] is None
    assert not result["filter_effect"]["static"]["available"]
    report = (output / "report.md").read_text(encoding="utf-8")
    assert "未提供实际移动距离" in report
    assert "未提供实际旋转角度" in report
    assert "不声称绝对精度" in report

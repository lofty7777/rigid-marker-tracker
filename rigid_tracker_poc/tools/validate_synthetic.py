#!/usr/bin/env python3
"""Quantitative synthetic validation of the same numerical/vision modules.

This does not replace physical camera validation. It isolates solver bias,
noise sensitivity, distance behavior, planar ambiguity and real barcode
detection on rendered camera frames.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from rigid_tracker.filtering import FilterSettings, PoseStabilizer
from rigid_tracker.geometry import (
    euler_xyz_deg_from_matrix,
    rotation_angle_deg,
    rotation_from_rpy_deg,
)
from rigid_tracker.markers import MarkerDetector
from rigid_tracker.models import MarkerDetection
from rigid_tracker.pose import RigidPoseEstimator
from rigid_tracker.printable import render_target_board
from rigid_tracker.targets import load_target


K = np.array([[850.0, 0.0, 640.0], [0.0, 850.0, 360.0], [0.0, 0.0, 1.0]], dtype=np.float64)
D = np.zeros((5, 1), dtype=np.float64)


def projected_detections(target, rotation, translation, visible_ids=None, noise_px=0.0, rng=None):
    ids = target.marker_ids if visible_ids is None else visible_ids
    rvec, _ = cv2.Rodrigues(rotation)
    result = []
    for marker_id in ids:
        points, _ = cv2.projectPoints(
            target.corners_in_target(target.marker_by_id[marker_id]),
            rvec,
            translation.reshape(3, 1),
            K,
            D,
        )
        points = points.reshape(4, 2)
        if rng is not None and noise_px:
            points += rng.normal(0.0, noise_px, points.shape)
        result.append(MarkerDetection(marker_id, points))
    return result


def render_frame(target, board, rotation, translation):
    us = np.array([0.0, board.width_px - 1.0, board.width_px - 1.0, 0.0])
    vs = np.array([0.0, 0.0, board.height_px - 1.0, board.height_px - 1.0])
    xs = board.left_bound_m + us / board.pixels_per_meter
    ys = board.top_bound_m + vs / board.pixels_per_meter
    camera_points = np.column_stack([xs, ys, np.zeros(4)]) @ rotation.T + translation
    pixels = (K @ camera_points.T).T
    pixels = pixels[:, :2] / pixels[:, 2:3]
    homography = cv2.getPerspectiveTransform(
        np.column_stack([us, vs]).astype(np.float32), pixels.astype(np.float32)
    )
    return cv2.warpPerspective(board.texture, homography, (1280, 720), borderValue=(230, 230, 230)), homography


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", default="configs/demo_target.json")
    parser.add_argument("--markdown", default="generated/SYNTHETIC_VALIDATION.md")
    parser.add_argument("--json", default="generated/synthetic_validation.json")
    parser.add_argument("--preview", default="generated/validation_preview.png")
    args = parser.parse_args()
    target = load_target(args.target)
    report: dict[str, object] = {}
    lines = [
        "# 合成几何与渲染图像验证",
        "",
        "这些数值来自实际运行本目录实现所得的合成投影/渲染图像，不代表已经完成实物相机测试。",
        "",
    ]

    # 1. Translation truth table.
    translation_rows = []
    estimator = RigidPoseEstimator(target, K, D)
    for index, truth in enumerate(
        [
            np.array([0.0, 0.0, 0.60]),
            np.array([0.06, 0.0, 0.60]),
            np.array([-0.06, 0.0, 0.60]),
            np.array([0.0, 0.04, 0.60]),
            np.array([0.0, -0.04, 0.60]),
            np.array([0.0, 0.0, 0.50]),
            np.array([0.0, 0.0, 0.72]),
        ]
    ):
        result = estimator.estimate(projected_detections(target, np.eye(3), truth), index / 30.0)
        assert result.valid and result.raw is not None
        error_mm = (result.raw.translation_m - truth) * 1000.0
        translation_rows.append({"truth_m": truth.tolist(), "measured_m": result.raw.translation_m.tolist(), "error_mm": error_mm.tolist()})
    report["translation"] = translation_rows
    max_translation_error = max(abs(v) for row in translation_rows for v in row["error_mm"])
    lines.extend(["## 平移真值", "", f"7 个已知位姿的最大单轴误差：**{max_translation_error:.6f} mm**。", "", "| 真值 XYZ (mm) | 测得 XYZ (mm) | 误差 XYZ (mm) |", "|---|---|---|"])
    for row in translation_rows:
        lines.append(f"| {np.array(row['truth_m'])*1000} | {np.array(row['measured_m'])*1000} | {row['error_mm']} |")
    lines.append("")

    # 2. Rotation truth table using fresh estimators so each pose is tested independently.
    rotation_rows = []
    for rpy in [(0, 0, 0), (15, 0, 0), (0, 15, 0), (0, 0, 25), (15, -10, 25), (-20, 15, -30)]:
        truth_rotation = rotation_from_rpy_deg(*rpy)
        truth_translation = np.array([0.01, -0.01, 0.65])
        result = RigidPoseEstimator(target, K, D).estimate(
            projected_detections(target, truth_rotation, truth_translation)
        )
        assert result.valid and result.raw is not None
        rotation_rows.append(
            {
                "truth_rpy_deg": list(rpy),
                "measured_rpy_deg": result.raw.euler_xyz_deg.tolist(),
                "rotation_error_deg": rotation_angle_deg(result.raw.rotation_matrix, truth_rotation),
                "translation_error_mm": float(np.linalg.norm(result.raw.translation_m - truth_translation) * 1000.0),
            }
        )
    report["rotation"] = rotation_rows
    max_angle_error = max(row["rotation_error_deg"] for row in rotation_rows)
    lines.extend(["## 旋转真值", "", f"6 个旋转的最大测地角误差：**{max_angle_error:.8f}°**。", "", "| 真值 RPY | 测得 RPY | 测地角误差 |", "|---|---|---|"])
    for row in rotation_rows:
        lines.append(f"| {row['truth_rpy_deg']} | {np.round(row['measured_rpy_deg'], 5).tolist()} | {row['rotation_error_deg']:.3e}° |")
    lines.append("")

    # 3. Fixed pose with independent Gaussian corner noise. This models detector noise, not real camera noise.
    estimator = RigidPoseEstimator(target, K, D)
    stabilizer = PoseStabilizer(FilterSettings(position_alpha=0.35, rotation_alpha=0.25))
    rng = np.random.default_rng(20261217)
    truth_rotation = rotation_from_rpy_deg(5, -4, 7)
    truth_translation = np.array([0.02, -0.01, 0.62])
    raw_pos, filt_pos, raw_rpy, filt_rpy, raw_rmse = [], [], [], [], []
    for index in range(1000):
        result = estimator.estimate(
            projected_detections(target, truth_rotation, truth_translation, noise_px=0.2, rng=rng), index / 30.0
        )
        assert result.valid and result.raw is not None
        filtered = stabilizer.update(result.raw, index / 30.0)
        raw_pos.append(result.raw.translation_m)
        filt_pos.append(filtered.translation_m)
        raw_rpy.append(result.raw.euler_xyz_deg)
        filt_rpy.append(filtered.euler_xyz_deg)
        raw_rmse.append(result.raw.reprojection_rmse_px)
    raw_pos, filt_pos = np.array(raw_pos)[60:], np.array(filt_pos)[60:]
    raw_rpy, filt_rpy = np.array(raw_rpy)[60:], np.array(filt_rpy)[60:]
    stationary = {
        "corner_noise_sigma_px": 0.2,
        "samples_after_warmup": len(raw_pos),
        "raw_position_std_mm": (np.std(raw_pos, axis=0) * 1000.0).tolist(),
        "filtered_position_std_mm": (np.std(filt_pos, axis=0) * 1000.0).tolist(),
        "raw_rpy_std_deg": np.std(raw_rpy, axis=0).tolist(),
        "filtered_rpy_std_deg": np.std(filt_rpy, axis=0).tolist(),
        "mean_reprojection_rmse_px": float(np.mean(raw_rmse)),
    }
    report["stationary"] = stationary
    lines.extend(
        [
            "## 静止抖动",
            "",
            "固定姿态 `(20,-10,620) mm`、`RPY=(5,-4,7)°`；每角点加入标准差 0.2 px 的独立高斯噪声，运行 1000 帧，排除前 60 帧滤波预热。",
            "",
            f"- 原始位置标准差 XYZ：{np.round(stationary['raw_position_std_mm'], 4).tolist()} mm",
            f"- 滤波位置标准差 XYZ：{np.round(stationary['filtered_position_std_mm'], 4).tolist()} mm",
            f"- 原始 RPY 标准差：{np.round(stationary['raw_rpy_std_deg'], 4).tolist()}°",
            f"- 滤波 RPY 标准差：{np.round(stationary['filtered_rpy_std_deg'], 4).tolist()}°",
            f"- 平均重投影像素 RMSE：{stationary['mean_reprojection_rmse_px']:.4f} px",
            "",
        ]
    )

    # 4. Distance sweep.
    distance_rows = []
    for depth in [0.35, 0.50, 0.65, 1.00, 1.50]:
        estimator = RigidPoseEstimator(target, K, D)
        stabilizer = PoseStabilizer(FilterSettings())
        rng = np.random.default_rng(77)
        truth = np.array([0.0, 0.0, depth])
        raw_samples, filt_samples = [], []
        for index in range(400):
            result = estimator.estimate(
                projected_detections(target, np.eye(3), truth, noise_px=0.15, rng=rng), index / 30.0
            )
            assert result.valid and result.raw is not None
            raw_samples.append(result.raw.translation_m)
            filt_samples.append(stabilizer.update(result.raw, index / 30.0).translation_m)
        raw_samples, filt_samples = np.array(raw_samples), np.array(filt_samples)
        distance_rows.append(
            {
                "truth_z_m": depth,
                "raw_mean_bias_xyz_mm": ((np.mean(raw_samples, axis=0) - truth) * 1000.0).tolist(),
                "raw_std_xyz_mm": (np.std(raw_samples, axis=0) * 1000.0).tolist(),
                "filtered_std_z_mm": float(np.std(filt_samples[:, 2]) * 1000.0),
            }
        )
    report["distance"] = distance_rows
    lines.extend(["## 距离扫描", "", "每角点高斯噪声 0.15 px，每距离 400 帧。", "", "| 真值 Z (mm) | 原始均值偏差 Z (mm) | 原始 Z 标准差 (mm) | 滤波 Z 标准差 (mm) | 原始 X/Y 标准差 (mm) |", "|---|---:|---:|---:|---|"])
    for row in distance_rows:
        lines.append(
            f"| {row['truth_z_m']*1000:.0f} | {row['raw_mean_bias_xyz_mm'][2]:+.4f} | {row['raw_std_xyz_mm'][2]:.4f} | {row['filtered_std_z_mm']:.4f} | {row['raw_std_xyz_mm'][0]:.4f}/{row['raw_std_xyz_mm'][1]:.4f} |"
        )
    lines.append("")

    # 5. Missing marker tests using exact projected corners.
    occlusion_rows = []
    truth_rotation = rotation_from_rpy_deg(8, -6, 12)
    truth_translation = np.array([0.015, -0.01, 0.62])
    for ids in [target.marker_ids, (10, 11, 12), (10, 11), (10, 13)]:
        result = RigidPoseEstimator(target, K, D).estimate(
            projected_detections(target, truth_rotation, truth_translation, visible_ids=ids)
        )
        assert result.valid and result.raw is not None
        occlusion_rows.append(
            {
                "visible_ids": list(ids),
                "corners": result.raw.used_corner_count,
                "translation_error_mm": float(np.linalg.norm(result.raw.translation_m - truth_translation) * 1000.0),
                "rotation_error_deg": rotation_angle_deg(result.raw.rotation_matrix, truth_rotation),
            }
        )
    report["occlusion_projected"] = occlusion_rows
    lines.extend(["## 部分遮挡：几何投影", "", "| 可见 ID | 联合角点数 | 位置误差 (mm) | 旋转误差 (°) |", "|---|---:|---:|---:|"])
    for row in occlusion_rows:
        lines.append(f"| {row['visible_ids']} | {row['corners']} | {row['translation_error_mm']:.6f} | {row['rotation_error_deg']:.3e} |")
    lines.append("")

    # 6. Actual OpenCV barcode detection on rendered frames.
    board = render_target_board(target)
    rendered_rows = []
    for label, truth_rotation, truth_translation, hide_id in [
        ("front", np.eye(3), np.array([0.0, 0.0, 0.60]), None),
        ("tilted", rotation_from_rpy_deg(10, -8, 15), np.array([0.03, -0.02, 0.65]), None),
        ("occluded_front", np.eye(3), np.array([0.0, 0.0, 0.60]), 12),
    ]:
        frame, homography = render_frame(target, board, truth_rotation, truth_translation)
        if hide_id is not None:
            corners_target = target.corners_in_target(target.marker_by_id[hide_id])
            u = (corners_target[:, 0] - board.left_bound_m) * board.pixels_per_meter
            v = (corners_target[:, 1] - board.top_bound_m) * board.pixels_per_meter
            polygon = cv2.perspectiveTransform(
                np.column_stack([u, v]).astype(np.float32).reshape(-1, 1, 2), homography
            ).reshape(-1, 2)
            centre = polygon.mean(axis=0)
            cv2.fillConvexPoly(frame, np.rint(centre + (polygon - centre) * 1.15).astype(np.int32), (230, 230, 230))
        detection_frame = MarkerDetector(target.dictionary_name).detect(frame, target.marker_ids)
        result = RigidPoseEstimator(target, K, D).estimate(detection_frame.detections)
        assert result.valid and result.raw is not None
        rendered_rows.append(
            {
                "case": label,
                "detected_ids": [item.marker_id for item in detection_frame.detections],
                "corner_count": result.raw.used_corner_count,
                "translation_error_mm": float(np.linalg.norm(result.raw.translation_m - truth_translation) * 1000.0),
                "rotation_error_deg": rotation_angle_deg(result.raw.rotation_matrix, truth_rotation),
                "reprojection_rmse_px": result.raw.reprojection_rmse_px,
            }
        )
        if label == "tilted":
            from rigid_tracker.visualization import draw_result

            calibration = type("Cal", (), {})()
            calibration.camera_matrix = K
            calibration.distortion_coefficients = D
            calibration.calibrated = True
            preview = draw_result(frame, detection_frame, result, calibration, target.name, len(target.markers), 30.0, False)
            preview_path = Path(args.preview)
            preview_path.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(preview_path), preview)
    report["rendered_detector"] = rendered_rows
    lines.extend(["## 部分遮挡与整条视觉链路：真实渲染图像", "", "检测器实际从 1280×720 合成 BGR 帧中找到 OpenCV 字典中的 6×6 AprilTag36h11 编码，再由同一多标记求解器计算姿态。", "", "| 场景 | 检测到的 ID | 角点 | 位置误差 (mm) | 旋转误差 (°) | 重投影 RMSE (px) |", "|---|---|---:|---:|---:|---:|"])
    for row in rendered_rows:
        lines.append(f"| {row['case']} | {row['detected_ids']} | {row['corner_count']} | {row['translation_error_mm']:.4f} | {row['rotation_error_deg']:.4f} | {row['reprojection_rmse_px']:.4f} |")
    lines.extend(["", "渲染帧的 `front` 姿态偏差包含位图栅格化和 OpenCV 亚像素检测误差；几何投影表则单独验证求解器。", ""])

    markdown_path, json_path = Path(args.markdown), Path(args.json)
    markdown_path.parent.mkdir(parents=True, exist_ok=True)
    markdown_path.write_text("\n".join(lines), encoding="utf-8")
    json_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(markdown_path.read_text(encoding="utf-8"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

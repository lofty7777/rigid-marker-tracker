"""OpenCV result view: outlines, projected corners, axes and numerical HUD."""

from __future__ import annotations

import cv2
import numpy as np

from .camera_io import CameraCalibration
from .markers import DetectionFrame
from .models import PoseResult


def _format_float(value: float, width: int = 9, digits: int = 4) -> str:
    return f"{value:+{width}.{digits}f}"


def draw_result(
    frame: np.ndarray,
    detection_frame: DetectionFrame,
    result: PoseResult,
    calibration: CameraCalibration,
    target_name: str,
    target_marker_count: int,
    fps: float,
    filter_enabled: bool,
    axes_length_m: float = 0.08,
) -> np.ndarray:
    canvas = frame.copy()
    h, w = canvas.shape[:2]

    # Draw all markers returned by the detector, including IDs outside this target.
    if detection_frame.ids is not None and len(detection_frame.corners):
        cv2.aruco.drawDetectedMarkers(canvas, detection_frame.corners, detection_frame.ids)

    displayed = result.displayed
    if result.valid and displayed is not None:
        origin_px, _ = cv2.projectPoints(
            np.array([[0.0, 0.0, 0.0]], dtype=np.float64),
            displayed.rotation_vector,
            displayed.translation_vector_m,
            calibration.camera_matrix,
            calibration.distortion_coefficients,
        )
        cv2.drawFrameAxes(
            canvas,
            calibration.camera_matrix,
            calibration.distortion_coefficients,
            displayed.rotation_vector,
            displayed.translation_vector_m,
            float(axes_length_m),
            3,
        )
        cv2.circle(canvas, tuple(np.rint(origin_px.reshape(2)).astype(int)), 4, (0, 255, 255), -1)

    # Raw inlier-candidate projections show what the reported RMSE measured.
    if result.raw is not None:
        for point in result.raw.projected_points_px:
            cv2.circle(canvas, tuple(np.rint(point).astype(int)), 3, (255, 180, 0), 1, cv2.LINE_AA)

    status = "TRACKING" if result.valid else "NO VALID POSE"
    accent = (70, 230, 100) if result.valid else (70, 100, 255)
    panel_w = min(max(560, int(w * 0.54)), w - 20)
    panel_h = 242 if w >= 900 else 258
    overlay = canvas.copy()
    cv2.rectangle(overlay, (10, 10), (10 + panel_w, 10 + panel_h), (18, 22, 28), -1)
    cv2.addWeighted(overlay, 0.82, canvas, 0.18, 0.0, canvas)
    cv2.rectangle(canvas, (10, 10), (10 + panel_w, 10 + panel_h), accent, 2)
    scale = 0.56 if w >= 900 else 0.43

    def put(line_no: int, text: str, color: tuple[int, int, int] = (230, 235, 240)) -> None:
        y = 36 + line_no * 28
        cv2.putText(canvas, text, (22, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)

    cal_label = "CALIBRATED" if calibration.calibrated else "UNCALIBRATED"
    put(0, f"{target_name}  |  {status}  |  {fps:5.1f} FPS  |  {cal_label}", accent)
    if result.raw is not None and displayed is not None:
        p = displayed.translation_m * 1000.0
        q = displayed.quaternion_xyzw
        rpy = displayed.euler_xyz_deg
        put(1, f"XYZ mm : {_format_float(p[0], 9, 2)} {_format_float(p[1], 9, 2)} {_format_float(p[2], 9, 2)}   (X right, Y down, Z forward)")
        put(2, f"Quat xyzw: {_format_float(q[0], 8, 4)} {_format_float(q[1], 8, 4)} {_format_float(q[2], 8, 4)} {_format_float(q[3], 8, 4)}")
        put(3, f"RPY deg: {_format_float(rpy[0], 8, 2)} {_format_float(rpy[1], 8, 2)} {_format_float(rpy[2], 8, 2)}   (Rz*Ry*Rx)")
        put(4, f"Reproj : RMSE {result.raw.reprojection_rmse_px:6.3f} px   max {result.raw.reprojection_max_px:6.3f} px")
        put(5, f"Visible: {list(result.visible_marker_ids)}  ({len(result.visible_marker_ids)}/{target_marker_count})   Joint corners: {result.raw.used_corner_count}")
    else:
        put(1, f"Reason: {result.reason}", (120, 180, 255))
        put(2, f"Visible IDs: {list(result.visible_marker_ids)}  ({len(result.visible_marker_ids)}/{target_marker_count})")
        put(3, "All usable visible marker corners are submitted together when enough IDs are visible.")
        put(4, "Check lighting, focus, print scale, target distances and occlusion.")
        put(5, "Configured marker IDs: see target JSON; Q=quit, F=toggle filter, S=snapshot")
    put(6, f"Filter: {'ON (axes/HUD filtered)' if filter_enabled else 'OFF (raw PnP)'}   cyan circles=projected corners   axes: X red, Y green, Z blue", (170, 190, 205))
    return canvas


def draw_multi_result(
    frame: np.ndarray,
    detection_frame: DetectionFrame,
    results: dict[str, PoseResult],
    active_keys: list[str] | tuple[str, ...],
    calibration: CameraCalibration,
    target_names: dict[str, str],
    fps: float,
    filter_enabled: bool,
    axes_length_m: float = 0.08,
) -> np.ndarray:
    """Draw independent 6DoF axes, labels and HUD blocks for multiple targets."""

    canvas = frame.copy()
    h, w = canvas.shape[:2]
    palette = {"A": (0, 215, 255), "B": (255, 150, 0), "C": (210, 80, 210), "D": (80, 210, 210)}
    if detection_frame.ids is not None and len(detection_frame.corners):
        cv2.aruco.drawDetectedMarkers(canvas, detection_frame.corners, detection_frame.ids)

    for key in active_keys:
        result = results.get(key)
        displayed = result.displayed if result is not None else None
        if result is None or not result.valid or displayed is None:
            continue
        color = palette.get(key, (220, 220, 220))
        origin_px, _ = cv2.projectPoints(
            np.array([[0.0, 0.0, 0.0]], dtype=np.float64),
            displayed.rotation_vector,
            displayed.translation_vector_m,
            calibration.camera_matrix,
            calibration.distortion_coefficients,
        )
        origin = tuple(np.rint(origin_px.reshape(2)).astype(int))
        cv2.drawFrameAxes(
            canvas,
            calibration.camera_matrix,
            calibration.distortion_coefficients,
            displayed.rotation_vector,
            displayed.translation_vector_m,
            float(axes_length_m),
            3,
        )
        cv2.circle(canvas, origin, 6, color, -1)
        label_pos = (origin[0] + 8, max(24, origin[1] - 9))
        cv2.putText(canvas, key, label_pos, cv2.FONT_HERSHEY_SIMPLEX, 0.95, (0, 0, 0), 6, cv2.LINE_AA)
        cv2.putText(canvas, key, label_pos, cv2.FONT_HERSHEY_SIMPLEX, 0.95, color, 3, cv2.LINE_AA)
        if result.raw is not None:
            for point in result.raw.projected_points_px:
                cv2.circle(canvas, tuple(np.rint(point).astype(int)), 3, color, 1, cv2.LINE_AA)

    panel_w = min(max(610, int(w * 0.50)), w - 20)
    line_h = 23
    block_lines = 5
    panel_h = 34 + len(active_keys) * (block_lines * line_h + 10) + 28
    overlay = canvas.copy()
    cv2.rectangle(overlay, (10, 10), (10 + panel_w, 10 + panel_h), (18, 22, 28), -1)
    cv2.addWeighted(overlay, 0.84, canvas, 0.16, 0.0, canvas)
    cv2.rectangle(canvas, (10, 10), (10 + panel_w, 10 + panel_h), (70, 150, 210), 2)
    cv2.putText(
        canvas,
        f"MULTI-TARGET  |  {fps:5.1f} FPS  |  filter {'ON' if filter_enabled else 'OFF (raw PnP)'}",
        (22, 33),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (235, 240, 245),
        1,
        cv2.LINE_AA,
    )
    y = 57
    for key in active_keys:
        result = results.get(key)
        color = palette.get(key, (220, 220, 220))
        if result is None:
            cv2.putText(canvas, f"{key}: no result", (22, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1, cv2.LINE_AA)
            y += block_lines * line_h + 10
            continue
        displayed = result.displayed
        state = "TRACKING" if result.valid else "NO VALID POSE"
        cv2.putText(canvas, f"{key}  {target_names.get(key, '')}  |  {state}", (22, y), cv2.FONT_HERSHEY_SIMPLEX, 0.53, color, 1, cv2.LINE_AA)
        y += line_h
        if displayed is None:
            cv2.putText(canvas, f"  {result.reason}  visible={list(result.visible_marker_ids)}", (22, y), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (130, 180, 255), 1, cv2.LINE_AA)
            y += line_h * 4
        else:
            p = displayed.translation_m * 1000.0
            q = displayed.quaternion_xyzw
            rpy = displayed.euler_xyz_deg
            cv2.putText(canvas, f"  XYZ mm   {p[0]:+9.2f} {p[1]:+9.2f} {p[2]:+9.2f}", (22, y), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (230, 235, 240), 1, cv2.LINE_AA)
            y += line_h
            cv2.putText(canvas, f"  q xyzw   {q[0]:+.5f} {q[1]:+.5f} {q[2]:+.5f} {q[3]:+.5f}", (22, y), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (230, 235, 240), 1, cv2.LINE_AA)
            y += line_h
            cv2.putText(canvas, f"  RPY deg {rpy[0]:+8.2f} {rpy[1]:+8.2f} {rpy[2]:+8.2f}   RMSE {result.raw.reprojection_rmse_px:6.3f} px (max {result.raw.reprojection_max_px:6.3f})", (22, y), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (230, 235, 240), 1, cv2.LINE_AA)
            y += line_h
            cv2.putText(canvas, f"  IDs {list(result.visible_marker_ids)}   joint corners {result.raw.used_corner_count}", (22, y), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (180, 195, 210), 1, cv2.LINE_AA)
            y += line_h
        y += 10
    return canvas

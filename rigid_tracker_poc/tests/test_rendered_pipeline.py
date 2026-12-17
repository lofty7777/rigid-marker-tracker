from __future__ import annotations

import cv2
import numpy as np
import pytest

from rigid_tracker.geometry import rotation_angle_deg, rotation_from_rpy_deg
from rigid_tracker.markers import MarkerDetector
from rigid_tracker.pose import RigidPoseEstimator
from rigid_tracker.printable import render_target_board


def render_board(target, camera_matrix, rotation, translation, width=1280, height=720):
    board = render_target_board(target)
    us = np.array([0.0, board.width_px - 1.0, board.width_px - 1.0, 0.0], dtype=np.float64)
    vs = np.array([0.0, 0.0, board.height_px - 1.0, board.height_px - 1.0], dtype=np.float64)
    xs = board.left_bound_m + us / board.pixels_per_meter
    ys = board.top_bound_m + vs / board.pixels_per_meter
    camera_points = np.column_stack([xs, ys, np.zeros(4)]) @ rotation.T + translation
    pixels = (camera_matrix @ camera_points.T).T
    pixels = pixels[:, :2] / pixels[:, 2:3]
    homography = cv2.getPerspectiveTransform(
        np.column_stack([us, vs]).astype(np.float32), pixels.astype(np.float32)
    )
    frame = cv2.warpPerspective(board.texture, homography, (width, height), borderValue=(230, 230, 230))
    return frame, board, homography


def test_generated_barcodes_detect_and_jointly_solve(target, camera_matrix):
    rotation = rotation_from_rpy_deg(10, -8, 15)
    translation = np.array([0.03, -0.02, 0.65])
    frame, _, _ = render_board(target, camera_matrix, rotation, translation)
    detection_frame = MarkerDetector(target.dictionary_name).detect(frame, target.marker_ids)
    assert [detection.marker_id for detection in detection_frame.detections] == [10, 11, 12, 13]
    result = RigidPoseEstimator(target, camera_matrix, np.zeros((5, 1))).estimate(detection_frame.detections)
    assert result.valid, result.reason
    assert result.raw.used_corner_count == 16
    assert np.linalg.norm(result.raw.translation_m - translation) < 0.002
    assert rotation_angle_deg(result.raw.rotation_matrix, rotation) < 1.0
    assert result.raw.reprojection_rmse_px < 0.8


def test_pipeline_continues_when_one_printed_marker_is_occluded(target, camera_matrix):
    rotation = np.eye(3)
    translation = np.array([0.0, 0.0, 0.60])
    frame, board, homography = render_board(target, camera_matrix, rotation, translation)
    hidden = target.marker_by_id[12]
    target_corners = target.corners_in_target(hidden)
    u = (target_corners[:, 0] - board.left_bound_m) * board.pixels_per_meter
    v = (target_corners[:, 1] - board.top_bound_m) * board.pixels_per_meter
    image_corners = cv2.perspectiveTransform(
        np.column_stack([u, v]).astype(np.float32).reshape(-1, 1, 2), homography
    ).reshape(-1, 2)
    center = image_corners.mean(axis=0)
    enlarged = center + (image_corners - center) * 1.15
    cv2.fillConvexPoly(frame, np.rint(enlarged).astype(np.int32), (230, 230, 230))
    detection_frame = MarkerDetector(target.dictionary_name).detect(frame, target.marker_ids)
    assert [detection.marker_id for detection in detection_frame.detections] == [10, 11, 13]
    result = RigidPoseEstimator(target, camera_matrix, np.zeros((5, 1))).estimate(detection_frame.detections)
    assert result.valid, result.reason
    assert result.raw.used_marker_ids == (10, 11, 13)
    assert result.raw.used_corner_count == 12
    assert np.linalg.norm(result.raw.translation_m - translation) < 0.004
    assert rotation_angle_deg(result.raw.rotation_matrix, rotation) < 1.5

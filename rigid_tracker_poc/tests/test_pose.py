from __future__ import annotations

import cv2
import numpy as np
import pytest

from rigid_tracker.filtering import FilterSettings, PoseStabilizer
from rigid_tracker.geometry import rotation_angle_deg, rotation_from_rpy_deg
from rigid_tracker.models import MarkerDetection
from rigid_tracker.pose import RigidPoseEstimator


def make_detections(target, camera_matrix, distortion, rotation, translation, visible_ids=None, noise_px=0.0, rng=None):
    visible = tuple(target.marker_ids if visible_ids is None else visible_ids)
    rvec, _ = cv2.Rodrigues(rotation)
    detections = []
    for marker_id in visible:
        marker = target.marker_by_id[marker_id]
        points, _ = cv2.projectPoints(
            target.corners_in_target(marker), rvec, translation.reshape(3, 1), camera_matrix, distortion
        )
        points = points.reshape(4, 2)
        if rng is not None and noise_px:
            points = points + rng.normal(0.0, noise_px, size=points.shape)
        detections.append(MarkerDetection(marker_id, points))
    return detections


def test_all_visible_corners_recover_translation(target, camera_matrix, no_distortion):
    estimator = RigidPoseEstimator(target, camera_matrix, no_distortion)
    for index, position in enumerate(
        [np.array([0.0, 0.0, 0.60]), np.array([0.07, -0.02, 0.64]), np.array([-0.05, 0.04, 0.72])]
    ):
        result = estimator.estimate(
            make_detections(target, camera_matrix, no_distortion, np.eye(3), position), index / 30.0
        )
        assert result.valid, result.reason
        assert result.raw.used_marker_ids == target.marker_ids
        assert result.raw.used_corner_count == 16
        np.testing.assert_allclose(result.raw.translation_m, position, atol=2e-5)
        assert result.raw.reprojection_rmse_px < 1e-3


@pytest.mark.parametrize("roll,pitch,yaw", [(0, 0, 10), (15, -10, 25), (-22, 15, -30), (10, 20, 35)])
def test_rotation_is_recovered(target, camera_matrix, no_distortion, roll, pitch, yaw):
    expected_rotation = rotation_from_rpy_deg(roll, pitch, yaw)
    result = RigidPoseEstimator(target, camera_matrix, no_distortion).estimate(
        make_detections(
            target, camera_matrix, no_distortion, expected_rotation, np.array([0.01, -0.01, 0.65])
        )
    )
    assert result.valid, result.reason
    assert rotation_angle_deg(result.raw.rotation_matrix, expected_rotation) < 2e-3
    random_exact = result.raw.reprojection_rmse_px < 1e-3
    assert random_exact


@pytest.mark.parametrize(
    "visible_ids,expected_count",
    [((10, 11, 12), 12), ((10, 11), 8), ((10, 13), 8)],
)
def test_partial_occlusion_uses_every_visible_marker(
    target, camera_matrix, no_distortion, visible_ids, expected_count
):
    rotation = rotation_from_rpy_deg(8, -6, 12)
    translation = np.array([0.015, -0.01, 0.62])
    result = RigidPoseEstimator(target, camera_matrix, no_distortion).estimate(
        make_detections(target, camera_matrix, no_distortion, rotation, translation, visible_ids=visible_ids)
    )
    assert result.valid, result.reason
    assert result.raw.used_marker_ids == visible_ids
    assert result.raw.used_corner_count == expected_count
    np.testing.assert_allclose(result.raw.translation_m, translation, atol=3e-5)
    assert rotation_angle_deg(result.raw.rotation_matrix, rotation) < 2e-3


def test_insufficient_markers_are_not_reported_as_valid(target, camera_matrix, no_distortion):
    result = RigidPoseEstimator(target, camera_matrix, no_distortion).estimate(
        make_detections(
            target,
            camera_matrix,
            no_distortion,
            np.eye(3),
            np.array([0.0, 0.0, 0.6]),
            visible_ids=(10,),
        )
    )
    assert not result.valid
    assert result.raw is None
    assert result.visible_marker_ids == (10,)
    assert "need >= 2" in result.reason


def test_static_pixel_noise_jitter_is_bounded_and_smoothed(target, camera_matrix, no_distortion):
    estimator = RigidPoseEstimator(target, camera_matrix, no_distortion)
    stabilizer = PoseStabilizer(FilterSettings(position_alpha=0.35, rotation_alpha=0.25))
    rng = np.random.default_rng(1234)
    rotation = rotation_from_rpy_deg(5, -4, 7)
    translation = np.array([0.02, -0.01, 0.62])
    raw_position, filtered_position, raw_euler, filtered_euler = [], [], [], []
    for index in range(500):
        timestamp = index / 30.0
        result = estimator.estimate(
            make_detections(
                target, camera_matrix, no_distortion, rotation, translation, noise_px=0.2, rng=rng
            ),
            timestamp,
        )
        assert result.valid, result.reason
        filtered = stabilizer.update(result.raw, timestamp)
        raw_position.append(result.raw.translation_m)
        filtered_position.append(filtered.translation_m)
        raw_euler.append(result.raw.euler_xyz_deg)
        filtered_euler.append(filtered.euler_xyz_deg)
    raw_position, filtered_position = np.array(raw_position), np.array(filtered_position)
    raw_euler, filtered_euler = np.array(raw_euler), np.array(filtered_euler)
    # Ignore the first second of filter warm-up in this comparison.
    raw_position, filtered_position = raw_position[30:], filtered_position[30:]
    raw_euler, filtered_euler = raw_euler[30:], filtered_euler[30:]
    assert np.max(np.std(raw_position, axis=0)) < 0.0005  # 0.5 mm
    roll_pitch_raw = np.std(raw_euler[:, :2], axis=0)
    roll_pitch_filtered = np.std(filtered_euler[:, :2], axis=0)
    assert np.max(roll_pitch_raw) < 0.6
    assert np.all(roll_pitch_filtered < roll_pitch_raw)
    assert np.mean(np.linalg.norm(filtered_position - raw_position, axis=1)) < 0.0008


def test_depth_noise_grows_with_distance(target, camera_matrix, no_distortion):
    depths = [0.35, 0.60, 1.00]
    z_std_mm = []
    for depth in depths:
        estimator = RigidPoseEstimator(target, camera_matrix, no_distortion)
        rng = np.random.default_rng(77)
        samples = []
        for index in range(180):
            result = estimator.estimate(
                make_detections(
                    target,
                    camera_matrix,
                    no_distortion,
                    np.eye(3),
                    np.array([0.0, 0.0, depth]),
                    noise_px=0.15,
                    rng=rng,
                ),
                index / 30.0,
            )
            assert result.valid, result.reason
            samples.append(result.raw.translation_m[2])
        z_std_mm.append(float(np.std(samples) * 1000.0))
    assert z_std_mm[0] < z_std_mm[1] < z_std_mm[2]
    assert z_std_mm[2] < 1.5

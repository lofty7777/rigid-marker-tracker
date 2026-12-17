from __future__ import annotations

import numpy as np
import pytest

from rigid_tracker.geometry import (
    euler_xyz_deg_from_matrix,
    matrix_from_quaternion,
    normalize_quaternion,
    quaternion_from_matrix,
    rotation_angle_deg,
    rotation_from_rpy_deg,
    slerp,
)


@pytest.mark.parametrize(
    "roll,pitch,yaw",
    [(0, 0, 0), (28, -17, 63), (-75, 32, -128), (10, 80, 45), (170, -20, 179)],
)
def test_quaternion_matrix_round_trip(roll, pitch, yaw):
    rotation = rotation_from_rpy_deg(roll, pitch, yaw)
    restored = matrix_from_quaternion(quaternion_from_matrix(rotation))
    np.testing.assert_allclose(restored, rotation, atol=1e-10)


@pytest.mark.parametrize(
    "roll,pitch,yaw",
    [(0, 0, 0), (20, 0, 0), (0, -15, 0), (0, 0, 42), (-25, 18, 73)],
)
def test_euler_convention_round_trip(roll, pitch, yaw):
    rotation = rotation_from_rpy_deg(roll, pitch, yaw)
    actual = euler_xyz_deg_from_matrix(rotation)
    np.testing.assert_allclose(actual, [roll, pitch, yaw], atol=1e-10)


def test_slerp_short_path_and_midpoint():
    q0 = quaternion_from_matrix(rotation_from_rpy_deg(0, 0, -20))
    q1 = quaternion_from_matrix(rotation_from_rpy_deg(0, 0, 40))
    # Use an explicitly opposite hemisphere representation.
    q1_negated = -q1
    midpoint = slerp(q0, q1_negated, 0.5)
    expected = quaternion_from_matrix(rotation_from_rpy_deg(0, 0, 10))
    assert abs(float(np.dot(midpoint, expected))) > 1.0 - 1e-12
    assert np.linalg.norm(midpoint) == pytest.approx(1.0)


def test_rotation_distance_and_zero_norm_rejection():
    a = rotation_from_rpy_deg(10, 20, 30)
    b = rotation_from_rpy_deg(10, 20, 50)
    assert rotation_angle_deg(a, b) == pytest.approx(20.0, abs=1e-9)
    with pytest.raises(ValueError):
        normalize_quaternion(np.zeros(4))


def test_profile_target_corner_order(target):
    marker = target.marker_by_id[10]
    corners = target.corners_in_target(marker)
    # TL, TR, BR, BL: X right, Y down in target coordinates.
    np.testing.assert_allclose(
        corners,
        [
            [-0.065, -0.065, 0.0],
            [-0.025, -0.065, 0.0],
            [-0.025, -0.025, 0.0],
            [-0.065, -0.025, 0.0],
        ],
        atol=1e-12,
    )

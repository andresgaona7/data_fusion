import numpy as np
import pytest

from week_07.robot_motion import (
    Pose2D,
    RobotConfig,
    WheelCommand,
    body_twist_from_wheels,
    global_to_robot,
    robot_to_global,
    rotation_matrix,
    simulate_trajectory,
    step_differential_drive,
    wrap_angle,
)


def test_wrap_angle_keeps_angles_in_expected_range() -> None:
    angles = np.array([-3 * np.pi, -np.pi, 0.0, np.pi, 3 * np.pi])

    wrapped = wrap_angle(angles)

    assert np.all(wrapped >= -np.pi)
    assert np.all(wrapped < np.pi)
    np.testing.assert_allclose(wrapped, [-np.pi, -np.pi, 0.0, -np.pi, -np.pi])


def test_rotation_matrix_is_orthonormal() -> None:
    rotation = rotation_matrix(0.7)

    np.testing.assert_allclose(rotation @ rotation.T, np.eye(2), atol=1e-12)
    assert np.linalg.det(rotation) == pytest.approx(1.0)


def test_robot_and_global_transforms_are_inverse() -> None:
    pose = Pose2D(2.0, -1.0, 0.8)
    points_robot = np.array([[1.0, 0.0], [0.0, 1.0], [-0.5, 0.2]])

    points_global = robot_to_global(points_robot, pose)
    recovered = global_to_robot(points_global, pose)

    np.testing.assert_allclose(recovered, points_robot, atol=1e-12)


def test_straight_motion_keeps_heading_and_y_constant() -> None:
    pose = step_differential_drive(
        Pose2D(0.0, 0.0, 0.0),
        left_wheel_mps=1.0,
        right_wheel_mps=1.0,
        dt_s=2.0,
        wheel_base_m=0.5,
    )

    assert pose.x_m == pytest.approx(2.0)
    assert pose.y_m == pytest.approx(0.0)
    assert pose.heading_rad == pytest.approx(0.0)


def test_turn_in_place_changes_heading_without_translation() -> None:
    pose = step_differential_drive(
        Pose2D(1.0, 2.0, 0.0),
        left_wheel_mps=-0.5,
        right_wheel_mps=0.5,
        dt_s=1.0,
        wheel_base_m=0.5,
    )

    assert pose.x_m == pytest.approx(1.0)
    assert pose.y_m == pytest.approx(2.0)
    assert pose.heading_rad == pytest.approx(2.0)


def test_curved_motion_matches_arc_radius() -> None:
    left = 0.5
    right = 1.0
    wheel_base = 0.5
    dt = 1.0
    forward, yaw_rate = body_twist_from_wheels(left, right, wheel_base)
    radius = forward / yaw_rate

    pose = step_differential_drive(
        Pose2D(0.0, 0.0, 0.0), left, right, dt, wheel_base
    )

    assert pose.heading_rad == pytest.approx(yaw_rate * dt)
    assert pose.x_m == pytest.approx(radius * np.sin(yaw_rate * dt))
    assert pose.y_m == pytest.approx(radius * (1.0 - np.cos(yaw_rate * dt)))


def test_simulate_trajectory_contains_requested_final_time() -> None:
    result = simulate_trajectory(
        [WheelCommand(0.4, 0.4, 1.0), WheelCommand(0.4, -0.4, 0.5)],
        RobotConfig(dt_s=0.1),
    )

    assert result.time_s[-1] == pytest.approx(1.5)
    assert result.poses.shape[1] == 3
    assert result.left_wheel_mps.shape == result.time_s.shape


def test_invalid_inputs_are_rejected() -> None:
    with pytest.raises(ValueError, match="wheel_base"):
        body_twist_from_wheels(1.0, 1.0, 0.0)

    with pytest.raises(ValueError, match="dt_s"):
        step_differential_drive(Pose2D(0.0, 0.0, 0.0), 1.0, 1.0, 0.0, 0.5)

    with pytest.raises(ValueError, match="commands"):
        simulate_trajectory([], RobotConfig())

    with pytest.raises(ValueError, match="points"):
        robot_to_global(np.array([1.0, 2.0, 3.0]), Pose2D(0.0, 0.0, 0.0))

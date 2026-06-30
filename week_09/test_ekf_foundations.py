import numpy as np
import pytest

from week_07.robot_motion import RobotConfig
from week_09.ekf_foundations import (
    EkfConfig,
    ekf_predict,
    ekf_update_gps,
    gps_jacobian,
    motion_jacobian,
    motion_model,
    numerical_jacobian,
    run_ekf_foundations,
)


def test_motion_jacobian_matches_numerical_finite_difference() -> None:
    state = np.array([1.2, -0.7, 0.8])
    left_wheel_mps = 0.35
    right_wheel_mps = 0.78
    dt_s = 0.05
    wheel_base_m = 0.55

    analytical = motion_jacobian(
        state, left_wheel_mps, right_wheel_mps, dt_s, wheel_base_m
    )
    numerical = numerical_jacobian(
        lambda x: motion_model(
            x, left_wheel_mps, right_wheel_mps, dt_s, wheel_base_m
        ),
        state,
    )

    np.testing.assert_allclose(analytical, numerical, atol=1e-8)


def test_gps_update_moves_estimate_toward_measurement() -> None:
    state = np.array([2.0, -1.0, 0.4])
    covariance = np.diag([1.0, 1.0, 0.2])
    measurement = np.array([1.0, 0.5])
    measurement_covariance = np.eye(2) * 0.25

    updated_state, updated_covariance = ekf_update_gps(
        state, covariance, measurement, measurement_covariance
    )

    assert np.linalg.norm(updated_state[:2] - measurement) < np.linalg.norm(
        state[:2] - measurement
    )
    assert updated_covariance[0, 0] < covariance[0, 0]
    assert updated_covariance[1, 1] < covariance[1, 1]
    assert updated_state[2] == pytest.approx(state[2])


def test_prediction_increases_uncertainty() -> None:
    state = np.array([0.0, 0.0, 0.0])
    covariance = np.eye(3) * 0.1
    process_covariance = np.diag([0.01, 0.01, 0.005])

    _, predicted_covariance = ekf_predict(
        state,
        covariance,
        left_wheel_mps=0.5,
        right_wheel_mps=0.7,
        dt_s=0.1,
        robot_config=RobotConfig(),
        process_covariance=process_covariance,
    )

    assert np.all(np.diag(predicted_covariance) > np.diag(covariance))


def test_ekf_run_is_deterministic_for_fixed_seed() -> None:
    first = run_ekf_foundations(ekf_config=EkfConfig(seed=123))
    second = run_ekf_foundations(ekf_config=EkfConfig(seed=123))

    np.testing.assert_allclose(first.estimates, second.estimates)
    np.testing.assert_allclose(first.gps_measurements, second.gps_measurements)
    assert first.position_rmse_m == pytest.approx(second.position_rmse_m)


def test_ekf_result_has_valid_shapes_and_jacobian_check() -> None:
    result = run_ekf_foundations()

    assert result.estimates.shape == result.truth.poses.shape
    assert result.covariances.shape == (result.truth.poses.shape[0], 3, 3)
    assert result.gps_measurements.shape[1] == 2
    assert gps_jacobian().shape == (2, 3)
    assert result.position_rmse_m < 0.45
    assert result.max_jacobian_error < 1e-7


def test_invalid_ekf_config_is_rejected() -> None:
    with pytest.raises(ValueError, match="gps_std_m"):
        run_ekf_foundations(ekf_config=EkfConfig(gps_std_m=0.0))

import numpy as np
import pytest

from week_08.sensor_simulation import SensorConfig
from week_10.multi_sensor_ekf import (
    MultiSensorEkfConfig,
    default_sensor_config,
    motion_model,
    predict,
    run_multi_sensor_ekf,
    scenario_commands,
    update_compass,
    update_gps,
)


def test_gps_update_moves_position_toward_measurement() -> None:
    state = np.array([2.0, -1.0, 0.5])
    covariance = np.diag([1.0, 1.0, 0.2])
    measurement = np.array([0.5, 0.25])

    updated_state, updated_covariance = update_gps(
        state, covariance, measurement, np.eye(2) * 0.16
    )

    assert np.linalg.norm(updated_state[:2] - measurement) < np.linalg.norm(
        state[:2] - measurement
    )
    assert updated_covariance[0, 0] < covariance[0, 0]
    assert updated_covariance[1, 1] < covariance[1, 1]
    assert updated_state[2] == pytest.approx(state[2])


def test_compass_update_wraps_heading_innovation() -> None:
    state = np.array([0.0, 0.0, np.pi - 0.05])
    covariance = np.diag([0.2, 0.2, 0.4])
    measurement_heading = -np.pi + 0.05

    updated_state, updated_covariance = update_compass(
        state, covariance, measurement_heading, np.array([[0.04]])
    )

    assert abs(updated_state[2]) > 2.9
    assert updated_covariance[2, 2] < covariance[2, 2]


def test_prediction_advances_state_and_uncertainty() -> None:
    state = np.array([0.0, 0.0, 0.0])
    covariance = np.eye(3) * 0.1

    predicted_state, predicted_covariance = predict(
        state,
        covariance,
        forward_mps=0.5,
        yaw_rate_radps=0.2,
        dt_s=0.5,
        config=MultiSensorEkfConfig(),
    )

    np.testing.assert_allclose(predicted_state, motion_model(state, 0.5, 0.2, 0.5))
    assert predicted_state[0] > state[0]
    assert np.all(np.diag(predicted_covariance) >= np.diag(covariance))


def test_multi_sensor_ekf_is_deterministic_for_fixed_seed() -> None:
    first = run_multi_sensor_ekf(sensor_config=default_sensor_config_with_seed(222))
    second = run_multi_sensor_ekf(sensor_config=default_sensor_config_with_seed(222))

    np.testing.assert_allclose(first.estimates, second.estimates)
    np.testing.assert_allclose(first.covariances, second.covariances)
    assert first.position_rmse_m == pytest.approx(second.position_rmse_m)


def test_multi_sensor_ekf_improves_over_encoder_dead_reckoning() -> None:
    result = run_multi_sensor_ekf()

    assert result.measurement_counts == {
        "encoder": 381,
        "gyro": 381,
        "compass": 39,
        "gps": 20,
    }
    assert result.position_rmse_m < result.dead_reckoning_position_rmse_m
    assert result.position_rmse_m < 0.45
    assert result.final_position_error_m < 0.45


def test_bad_initialization_and_overconfident_covariance_hurts_accuracy() -> None:
    baseline = run_multi_sensor_ekf(sensor_config=default_sensor_config_with_seed(99))
    bad = run_multi_sensor_ekf(
        sensor_config=default_sensor_config_with_seed(99),
        ekf_config=MultiSensorEkfConfig(
            initial_error=(2.0, -1.5, 1.2),
            initial_position_std_m=0.05,
            initial_heading_std_rad=0.03,
        ),
    )

    assert bad.position_rmse_m > baseline.position_rmse_m
    assert bad.max_position_error_m > baseline.max_position_error_m


def test_all_scenarios_run_with_finite_metrics() -> None:
    for scenario in ("mixed", "straight", "circle"):
        result = run_multi_sensor_ekf(
            commands=scenario_commands(scenario),
            sensor_config=default_sensor_config_with_seed(5),
        )

        assert np.isfinite(result.position_rmse_m)
        assert np.isfinite(result.max_position_error_m)
        assert result.estimates.shape[1] == 3


def test_invalid_config_is_rejected() -> None:
    with pytest.raises(ValueError, match="initial_position_std_m"):
        run_multi_sensor_ekf(
            ekf_config=MultiSensorEkfConfig(initial_position_std_m=0.0)
        )


def default_sensor_config_with_seed(seed: int) -> SensorConfig:
    base = default_sensor_config()
    return SensorConfig(
        encoder_rate_hz=base.encoder_rate_hz,
        gyro_rate_hz=base.gyro_rate_hz,
        compass_rate_hz=base.compass_rate_hz,
        gps_rate_hz=base.gps_rate_hz,
        encoder_noise_std_mps=base.encoder_noise_std_mps,
        encoder_bias_mps=base.encoder_bias_mps,
        gyro_noise_std_radps=base.gyro_noise_std_radps,
        gyro_bias_radps=base.gyro_bias_radps,
        compass_noise_std_rad=base.compass_noise_std_rad,
        compass_bias_rad=base.compass_bias_rad,
        gps_noise_std_m=base.gps_noise_std_m,
        gps_bias_m=base.gps_bias_m,
        timestamp_jitter_std_s=base.timestamp_jitter_std_s,
        latency_s=base.latency_s,
        seed=seed,
    )

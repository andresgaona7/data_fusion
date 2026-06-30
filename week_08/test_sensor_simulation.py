import numpy as np
import pytest

from week_07.robot_motion import RobotConfig, WheelCommand
from week_08.sensor_simulation import (
    Measurement,
    SensorConfig,
    command_at_time,
    dead_reckon_from_encoders,
    generate_measurements,
    measurement_counts,
    run_sensor_simulation,
)


def test_measurement_stream_is_sorted_and_contains_expected_sensors() -> None:
    result = run_sensor_simulation(sensor_config=SensorConfig(seed=7))

    timestamps = [measurement.timestamp_s for measurement in result.measurements]
    assert timestamps == sorted(timestamps)
    assert measurement_counts(result.measurements) == {
        "encoder": 381,
        "gyro": 381,
        "compass": 39,
        "gps": 20,
    }


def test_measurements_are_deterministic_for_fixed_seed() -> None:
    first = run_sensor_simulation(sensor_config=SensorConfig(seed=123))
    second = run_sensor_simulation(sensor_config=SensorConfig(seed=123))

    for first_measurement, second_measurement in zip(
        first.measurements, second.measurements, strict=True
    ):
        assert first_measurement.sensor_type == second_measurement.sensor_type
        assert first_measurement.timestamp_s == pytest.approx(
            second_measurement.timestamp_s
        )
        np.testing.assert_allclose(first_measurement.value, second_measurement.value)


def test_covariance_shapes_match_sensor_values() -> None:
    result = run_sensor_simulation(sensor_config=SensorConfig(seed=8))

    for measurement in result.measurements:
        assert measurement.covariance.shape == (
            measurement.value.size,
            measurement.value.size,
        )


def test_timestamp_jitter_does_not_break_dead_reckoning_baseline() -> None:
    result = run_sensor_simulation(
        sensor_config=SensorConfig(timestamp_jitter_std_s=0.03, latency_s=0.05)
    )

    timestamps = [measurement.timestamp_s for measurement in result.measurements]
    assert timestamps == sorted(timestamps)
    assert result.dead_reckoning_time_s[0] == pytest.approx(0.0)
    assert result.dead_reckoning_time_s[-1] == pytest.approx(result.truth.time_s[-1])
    assert np.isfinite(result.position_rmse_m)


def test_encoder_bias_increases_dead_reckoning_error() -> None:
    unbiased = run_sensor_simulation(
        sensor_config=SensorConfig(
            encoder_noise_std_mps=0.0,
            encoder_bias_mps=0.0,
            gyro_noise_std_radps=0.0,
            compass_noise_std_rad=0.0,
            gps_noise_std_m=0.0,
        )
    )
    biased = run_sensor_simulation(
        sensor_config=SensorConfig(
            encoder_noise_std_mps=0.0,
            encoder_bias_mps=0.08,
            gyro_noise_std_radps=0.0,
            compass_noise_std_rad=0.0,
            gps_noise_std_m=0.0,
        )
    )

    assert unbiased.position_rmse_m < 0.03
    assert biased.position_rmse_m > unbiased.position_rmse_m + 0.2


def test_dead_reckoning_requires_encoder_measurements() -> None:
    with pytest.raises(ValueError, match="encoder"):
        dead_reckon_from_encoders(
            [
                Measurement(
                    timestamp_s=0.0,
                    true_time_s=0.0,
                    sensor_type="gps",
                    value=np.array([0.0, 0.0]),
                    covariance=np.eye(2),
                )
            ],
            wheel_base_m=0.5,
        )


def test_command_lookup_uses_correct_segment() -> None:
    commands = [WheelCommand(0.1, 0.2, 1.0), WheelCommand(0.3, 0.4, 2.0)]

    assert command_at_time(commands, 0.5) == commands[0]
    assert command_at_time(commands, 1.5) == commands[1]
    assert command_at_time(commands, 5.0) == commands[1]


def test_invalid_sensor_config_is_rejected() -> None:
    truth = run_sensor_simulation().truth
    commands = [WheelCommand(0.1, 0.1, 1.0)]

    with pytest.raises(ValueError, match="encoder_rate"):
        generate_measurements(
            truth,
            commands,
            RobotConfig(),
            SensorConfig(encoder_rate_hz=0.0),
        )

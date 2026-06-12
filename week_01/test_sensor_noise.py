import numpy as np
import pytest

from week_01.sensor_noise import (
    SimulationConfig,
    root_mean_squared_error,
    simulate_position_sensor,
)


def test_noiseless_sensor_matches_ground_truth() -> None:
    result = simulate_position_sensor(
        SimulationConfig(
            noise_std_m=0.0,
            bias_m=0.0,
            drift_mps=0.0,
            outlier_probability=0.0,
        )
    )

    np.testing.assert_allclose(result.measurements_m, result.ground_truth_m)
    assert root_mean_squared_error(
        result.measurements_m, result.ground_truth_m
    ) == pytest.approx(0.0)


def test_constant_bias_produces_matching_error_and_rmse() -> None:
    bias_m = 1.25
    result = simulate_position_sensor(
        SimulationConfig(
            noise_std_m=0.0,
            bias_m=bias_m,
            drift_mps=0.0,
            outlier_probability=0.0,
        )
    )

    np.testing.assert_allclose(result.errors_m, bias_m)
    assert root_mean_squared_error(
        result.measurements_m, result.ground_truth_m
    ) == pytest.approx(bias_m)


def test_drift_error_grows_linearly_with_time() -> None:
    drift_mps = 0.2
    result = simulate_position_sensor(
        SimulationConfig(
            duration_s=5.0,
            noise_std_m=0.0,
            bias_m=0.0,
            drift_mps=drift_mps,
            outlier_probability=0.0,
        )
    )

    np.testing.assert_allclose(result.errors_m, drift_mps * result.time_s)


def test_seed_makes_simulation_repeatable() -> None:
    config = SimulationConfig(seed=42)

    first = simulate_position_sensor(config)
    second = simulate_position_sensor(config)

    np.testing.assert_array_equal(first.measurements_m, second.measurements_m)


def test_rmse_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="same shape"):
        root_mean_squared_error(np.array([1.0]), np.array([1.0, 2.0]))

    with pytest.raises(ValueError, match="empty"):
        root_mean_squared_error(np.array([]), np.array([]))


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("duration_s", 0.0),
        ("sample_rate_hz", 0.0),
        ("noise_std_m", -0.1),
        ("outlier_std_m", -0.1),
        ("outlier_probability", 1.1),
    ],
)
def test_invalid_configuration_is_rejected(field: str, value: float) -> None:
    config_values = {field: value}

    with pytest.raises(ValueError):
        simulate_position_sensor(SimulationConfig(**config_values))

import numpy as np
import pytest

from week_03.state_estimation import (
    SimulationConfig,
    integrate_acceleration,
    integrate_velocity,
    motion_model_predictions,
    run_experiment,
    simulate_motion,
)


def test_constant_velocity_integration_produces_linear_position() -> None:
    velocity_mps = np.full(6, 2.0)

    position_m = integrate_velocity(
        velocity_mps, dt_s=0.5, initial_position_m=1.0
    )

    np.testing.assert_allclose(position_m, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0])


def test_constant_acceleration_matches_kinematic_equations() -> None:
    acceleration_mps2 = np.full(5, 2.0)

    position_m, velocity_mps = integrate_acceleration(
        acceleration_mps2,
        dt_s=1.0,
        initial_position_m=0.0,
        initial_velocity_mps=0.0,
    )

    np.testing.assert_allclose(position_m, [0.0, 1.0, 4.0, 9.0, 16.0])
    np.testing.assert_allclose(velocity_mps, [0.0, 2.0, 4.0, 6.0, 8.0])


def test_noiseless_sensors_reconstruct_ground_truth() -> None:
    config = SimulationConfig(
        velocity_noise_std_mps=0.0,
        velocity_bias_mps=0.0,
        acceleration_noise_std_mps2=0.0,
        acceleration_bias_mps2=0.0,
    )

    result = run_experiment(config)

    np.testing.assert_allclose(
        result.position_from_velocity_m, result.simulation.true_position_m
    )
    np.testing.assert_allclose(
        result.position_from_acceleration_m, result.simulation.true_position_m
    )
    np.testing.assert_allclose(
        result.velocity_from_acceleration_mps,
        result.simulation.true_velocity_mps,
    )


def test_velocity_bias_accumulates_linearly_in_position() -> None:
    bias_mps = 0.2
    config = SimulationConfig(
        duration_s=5.0,
        velocity_noise_std_mps=0.0,
        velocity_bias_mps=bias_mps,
        acceleration_noise_std_mps2=0.0,
        acceleration_bias_mps2=0.0,
    )

    result = run_experiment(config)
    expected_error_m = bias_mps * result.simulation.time_s

    np.testing.assert_allclose(
        result.position_from_velocity_m - result.simulation.true_position_m,
        expected_error_m,
    )


def test_acceleration_bias_creates_growing_velocity_error() -> None:
    bias_mps2 = 0.1
    config = SimulationConfig(
        duration_s=5.0,
        velocity_noise_std_mps=0.0,
        velocity_bias_mps=0.0,
        acceleration_noise_std_mps2=0.0,
        acceleration_bias_mps2=bias_mps2,
    )

    result = run_experiment(config)
    expected_velocity_error_mps = bias_mps2 * result.simulation.time_s

    np.testing.assert_allclose(
        result.velocity_from_acceleration_mps
        - result.simulation.true_velocity_mps,
        expected_velocity_error_mps,
    )


def test_constant_velocity_model_predicts_constant_velocity_motion() -> None:
    position_m = np.array([0.0, 1.0, 2.0, 3.0])
    velocity_mps = np.ones(4)

    constant_position_m, constant_velocity_m = motion_model_predictions(
        position_m, velocity_mps, dt_s=1.0
    )

    np.testing.assert_allclose(constant_position_m, [0.0, 0.0, 1.0, 2.0])
    np.testing.assert_allclose(constant_velocity_m, position_m)


def test_simulation_is_repeatable_for_same_seed() -> None:
    config = SimulationConfig(seed=91)

    first = simulate_motion(config)
    second = simulate_motion(config)

    np.testing.assert_array_equal(
        first.measured_velocity_mps, second.measured_velocity_mps
    )
    np.testing.assert_array_equal(
        first.measured_acceleration_mps2,
        second.measured_acceleration_mps2,
    )


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("duration_s", 0.0),
        ("sample_rate_hz", 0.0),
        ("velocity_noise_std_mps", -0.1),
        ("acceleration_noise_std_mps2", -0.1),
    ],
)
def test_invalid_simulation_configuration_is_rejected(
    field: str, value: float
) -> None:
    with pytest.raises(ValueError):
        simulate_motion(SimulationConfig(**{field: value}))


def test_integration_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="empty"):
        integrate_velocity(np.array([]), dt_s=0.1)

    with pytest.raises(ValueError, match="positive"):
        integrate_acceleration(np.array([1.0]), dt_s=0.0)

    with pytest.raises(ValueError, match="same shape"):
        motion_model_predictions(
            np.array([0.0]), np.array([0.0, 1.0]), dt_s=0.1
        )

import numpy as np
import pytest

from week_04.complementary_filter import (
    SimulationConfig,
    complementary_filter,
    integrate_velocity,
    propagate_covariance,
    root_mean_squared_error,
    run_experiment,
    simulate_sensors,
)


def test_integrate_velocity_reconstructs_constant_velocity_motion() -> None:
    velocity_mps = np.full(5, 2.0)

    position_m = integrate_velocity(velocity_mps, dt_s=0.5)

    np.testing.assert_allclose(position_m, [0.0, 1.0, 2.0, 3.0, 4.0])


def test_covariance_propagation_grows_uncertainty_and_correlation() -> None:
    covariances = propagate_covariance(
        np.diag([0.25**2, 0.1**2]),
        dt_s=0.1,
        steps=100,
        acceleration_process_std_mps2=0.2,
    )

    assert covariances[-1, 0, 0] > covariances[0, 0, 0]
    assert covariances[-1, 1, 1] > covariances[0, 1, 1]
    assert covariances[-1, 0, 1] > 0
    np.testing.assert_allclose(covariances, np.swapaxes(covariances, 1, 2))


def test_complementary_alpha_one_matches_dead_reckoning() -> None:
    time_s = np.array([0.0, 1.0, 2.0, 3.0])
    velocity_mps = np.ones_like(time_s)
    absolute_time_s = np.array([0.0, 1.0, 2.0, 3.0])
    absolute_position_m = np.array([0.0, 10.0, 10.0, 10.0])

    dead_reckoning_m, complementary_m, update_indices = complementary_filter(
        time_s,
        velocity_mps,
        absolute_time_s,
        absolute_position_m,
        alpha=1.0,
    )

    np.testing.assert_allclose(dead_reckoning_m, complementary_m)
    np.testing.assert_array_equal(update_indices, [0, 1, 2, 3])


def test_complementary_alpha_zero_uses_absolute_measurements_at_updates() -> None:
    time_s = np.array([0.0, 1.0, 2.0])
    velocity_mps = np.ones_like(time_s)
    absolute_time_s = np.array([0.0, 1.0, 2.0])
    absolute_position_m = np.array([0.0, 4.0, 8.0])

    _, complementary_m, _ = complementary_filter(
        time_s,
        velocity_mps,
        absolute_time_s,
        absolute_position_m,
        alpha=0.0,
    )

    np.testing.assert_allclose(complementary_m, absolute_position_m)


def test_noiseless_complementary_filter_reconstructs_ground_truth() -> None:
    config = SimulationConfig(
        velocity_noise_std_mps=0.0,
        velocity_bias_mps=0.0,
        absolute_noise_std_m=0.0,
        absolute_position_bias_m=0.0,
    )

    result = run_experiment(config, alpha=0.85)

    np.testing.assert_allclose(
        result.filter_result.complementary_m,
        result.simulation.true_position_m,
        atol=1e-12,
    )


def test_complementary_filter_improves_biased_dead_reckoning() -> None:
    result = run_experiment(SimulationConfig(seed=7), alpha=0.85)
    truth = result.simulation.true_position_m

    dead_reckoning_rmse = root_mean_squared_error(
        result.filter_result.dead_reckoning_m, truth
    )
    complementary_rmse = root_mean_squared_error(
        result.filter_result.complementary_m, truth
    )

    assert complementary_rmse < dead_reckoning_rmse


def test_timestamp_offset_changes_update_count_and_error() -> None:
    baseline = run_experiment(SimulationConfig(seed=13), alpha=0.85)
    shifted = run_experiment(
        SimulationConfig(seed=13, timestamp_offset_s=0.5),
        alpha=0.85,
    )

    assert not np.array_equal(
        shifted.filter_result.update_indices,
        baseline.filter_result.update_indices,
    )
    assert not np.allclose(
        shifted.filter_result.complementary_m,
        baseline.filter_result.complementary_m,
    )


def test_simulation_is_repeatable_for_same_seed() -> None:
    config = SimulationConfig(seed=99)

    first = simulate_sensors(config)
    second = simulate_sensors(config)

    np.testing.assert_array_equal(
        first.measured_velocity_mps,
        second.measured_velocity_mps,
    )
    np.testing.assert_array_equal(
        first.absolute_position_m,
        second.absolute_position_m,
    )


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("duration_s", 0.0),
        ("fast_rate_hz", 0.0),
        ("absolute_rate_hz", 0.0),
        ("velocity_noise_std_mps", -0.1),
        ("absolute_noise_std_m", -0.1),
    ],
)
def test_invalid_simulation_configuration_is_rejected(
    field: str, value: float
) -> None:
    with pytest.raises(ValueError):
        simulate_sensors(SimulationConfig(**{field: value}))


def test_invalid_filter_and_covariance_inputs_are_rejected() -> None:
    with pytest.raises(ValueError, match="between 0 and 1"):
        complementary_filter(
            np.array([0.0, 1.0]),
            np.array([1.0, 1.0]),
            np.array([0.0]),
            np.array([0.0]),
            alpha=1.2,
        )

    with pytest.raises(ValueError, match="shape"):
        propagate_covariance(
            np.eye(3),
            dt_s=0.1,
            steps=2,
            acceleration_process_std_mps2=0.1,
        )

    with pytest.raises(ValueError, match="empty"):
        integrate_velocity(np.array([]), dt_s=0.1)

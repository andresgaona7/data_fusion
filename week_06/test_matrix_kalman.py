import numpy as np
import pytest

from week_06.matrix_kalman import (
    KalmanConfig,
    SimulationConfig,
    integrate_velocity,
    predict,
    process_matrices,
    root_mean_squared_error,
    run_experiment,
    simulate_sensors,
    update,
)


def test_process_matrices_match_constant_velocity_model() -> None:
    transition, process_noise = process_matrices(0.5, 0.2)

    np.testing.assert_allclose(transition, [[1.0, 0.5], [0.0, 1.0]])
    np.testing.assert_allclose(process_noise, process_noise.T)
    assert process_noise[1, 1] > process_noise[0, 0] > 0


def test_predict_step_propagates_state_and_covariance() -> None:
    transition, process_noise = process_matrices(1.0, 0.0)

    state, covariance = predict(
        np.array([2.0, 3.0]),
        np.eye(2),
        transition,
        process_noise,
    )

    np.testing.assert_allclose(state, [5.0, 3.0])
    np.testing.assert_allclose(covariance, [[2.0, 1.0], [1.0, 1.0]])


def test_position_update_matches_manual_calculation() -> None:
    state, covariance, innovation, gain = update(
        np.array([0.0, 0.0]),
        np.eye(2),
        measurement=2.0,
        observation=np.array([[1.0, 0.0]]),
        measurement_variance=1.0,
    )

    assert innovation == pytest.approx(2.0)
    np.testing.assert_allclose(gain, [0.5, 0.0])
    np.testing.assert_allclose(state, [1.0, 0.0])
    np.testing.assert_allclose(covariance, [[0.5, 0.0], [0.0, 1.0]])


def test_velocity_update_changes_velocity_state() -> None:
    state, _, _, gain = update(
        np.array([0.0, 1.0]),
        np.eye(2),
        measurement=3.0,
        observation=np.array([[0.0, 1.0]]),
        measurement_variance=1.0,
    )

    np.testing.assert_allclose(gain, [0.0, 0.5])
    np.testing.assert_allclose(state, [0.0, 2.0])


def test_filter_improves_over_dead_reckoning_position() -> None:
    result = run_experiment(SimulationConfig(seed=11), KalmanConfig())
    truth = result.simulation.true_position_m
    dead_reckoning_rmse = root_mean_squared_error(result.dead_reckoning_position_m, truth)
    kalman_rmse = root_mean_squared_error(result.kalman.posterior_state[:, 0], truth)

    assert kalman_rmse < dead_reckoning_rmse


def test_dropout_reduces_number_of_gps_updates() -> None:
    baseline = simulate_sensors(SimulationConfig(seed=3))
    dropout = simulate_sensors(
        SimulationConfig(seed=3, gps_dropout_start_s=10.0, gps_dropout_end_s=20.0)
    )

    assert np.count_nonzero(dropout.gps_available) < np.count_nonzero(baseline.gps_available)


def test_outlier_is_inserted_at_requested_time() -> None:
    simulation = simulate_sensors(SimulationConfig(gps_outlier_time_s=12.0))

    assert np.count_nonzero(simulation.gps_outlier_mask) == 1
    index = int(np.flatnonzero(simulation.gps_outlier_mask)[0])
    assert simulation.gps_available[index]
    assert np.isfinite(simulation.gps_position_m[index])


def test_simulation_is_repeatable_for_same_seed() -> None:
    first = simulate_sensors(SimulationConfig(seed=101))
    second = simulate_sensors(SimulationConfig(seed=101))

    np.testing.assert_array_equal(first.measured_velocity_mps, second.measured_velocity_mps)
    np.testing.assert_array_equal(
        np.isnan(first.gps_position_m), np.isnan(second.gps_position_m)
    )
    np.testing.assert_array_equal(
        first.gps_position_m[np.isfinite(first.gps_position_m)],
        second.gps_position_m[np.isfinite(second.gps_position_m)],
    )


def test_integrate_velocity_reconstructs_constant_velocity() -> None:
    position = integrate_velocity(np.full(5, 2.0), 0.5)

    np.testing.assert_allclose(position, [0.0, 1.0, 2.0, 3.0, 4.0])


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("duration_s", 0.0),
        ("sample_rate_hz", 0.0),
        ("gps_rate_hz", 0.0),
        ("velocity_noise_std_mps", -0.1),
        ("position_noise_std_m", -0.1),
    ],
)
def test_invalid_simulation_config_is_rejected(field: str, value: float) -> None:
    with pytest.raises(ValueError):
        simulate_sensors(SimulationConfig(**{field: value}))


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("acceleration_process_std_mps2", -0.1),
        ("position_measurement_variance", -0.1),
        ("velocity_measurement_variance", -0.1),
        ("initial_position_variance", -0.1),
        ("initial_velocity_variance", -0.1),
    ],
)
def test_invalid_kalman_config_is_rejected(field: str, value: float) -> None:
    with pytest.raises(ValueError):
        run_experiment(SimulationConfig(), KalmanConfig(**{field: value}))


def test_update_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="observation"):
        update(np.zeros(2), np.eye(2), 1.0, np.array([[1.0, 0.0, 0.0]]), 1.0)

    with pytest.raises(ValueError, match="measurement_variance"):
        update(np.zeros(2), np.eye(2), 1.0, np.array([[1.0, 0.0]]), -1.0)

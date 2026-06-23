import numpy as np
import pytest

from week_05.scalar_kalman import (
    KalmanConfig,
    SimulationConfig,
    root_mean_squared_error,
    run_experiment,
    run_scalar_kalman,
    scalar_kalman_step,
    simulate_measurements,
)


def test_scalar_kalman_step_matches_manual_calculation() -> None:
    step = scalar_kalman_step(
        posterior_estimate_m=10.0,
        posterior_variance=4.0,
        measurement_m=12.0,
        process_variance=1.0,
        measurement_variance=5.0,
    )

    assert step.prior_estimate_m == pytest.approx(10.0)
    assert step.prior_variance == pytest.approx(5.0)
    assert step.innovation_m == pytest.approx(2.0)
    assert step.innovation_variance == pytest.approx(10.0)
    assert step.kalman_gain == pytest.approx(0.5)
    assert step.posterior_estimate_m == pytest.approx(11.0)
    assert step.posterior_variance == pytest.approx(2.5)


def test_zero_measurement_variance_trusts_measurement_exactly() -> None:
    step = scalar_kalman_step(
        posterior_estimate_m=0.0,
        posterior_variance=1.0,
        measurement_m=5.0,
        process_variance=0.0,
        measurement_variance=0.0,
    )

    assert step.kalman_gain == pytest.approx(1.0)
    assert step.posterior_estimate_m == pytest.approx(5.0)
    assert step.posterior_variance == pytest.approx(0.0)


def test_higher_measurement_variance_reduces_gain() -> None:
    low_r = scalar_kalman_step(0.0, 1.0, 1.0, 0.1, 0.1)
    high_r = scalar_kalman_step(0.0, 1.0, 1.0, 0.1, 10.0)

    assert high_r.kalman_gain < low_r.kalman_gain


def test_higher_process_variance_increases_steady_state_gain() -> None:
    measurements = np.ones(50)
    low_q = run_scalar_kalman(
        measurements,
        KalmanConfig(process_variance=0.001, measurement_variance=1.0),
    )
    high_q = run_scalar_kalman(
        measurements,
        KalmanConfig(process_variance=1.0, measurement_variance=1.0),
    )

    assert high_q.kalman_gain[-1] > low_q.kalman_gain[-1]


def test_filter_improves_noisy_measurements_with_baseline_tuning() -> None:
    result = run_experiment(SimulationConfig(seed=8), KalmanConfig())
    truth = result.simulation.true_position_m

    measurement_rmse = root_mean_squared_error(
        result.simulation.measurements_m,
        truth,
    )
    posterior_rmse = root_mean_squared_error(
        result.kalman.posterior_estimate_m,
        truth,
    )

    assert posterior_rmse < measurement_rmse


def test_simulation_is_repeatable_for_same_seed() -> None:
    config = SimulationConfig(seed=101)

    first = simulate_measurements(config)
    second = simulate_measurements(config)

    np.testing.assert_array_equal(first.measurements_m, second.measurements_m)


def test_result_arrays_match_measurement_shape() -> None:
    measurements = np.array([1.0, 2.0, 3.0])

    result = run_scalar_kalman(measurements, KalmanConfig())

    assert result.posterior_estimate_m.shape == measurements.shape
    assert result.prior_estimate_m.shape == measurements.shape
    assert result.kalman_gain.shape == measurements.shape


@pytest.mark.parametrize(
    ("kwargs", "message"),
    [
        ({"posterior_variance": -1.0}, "posterior_variance"),
        ({"process_variance": -1.0}, "process_variance"),
        ({"measurement_variance": -1.0}, "measurement_variance"),
        (
            {
                "posterior_variance": 0.0,
                "process_variance": 0.0,
                "measurement_variance": 0.0,
            },
            "innovation_variance",
        ),
    ],
)
def test_scalar_step_rejects_invalid_inputs(
    kwargs: dict[str, float], message: str
) -> None:
    values = {
        "posterior_estimate_m": 0.0,
        "posterior_variance": 1.0,
        "measurement_m": 1.0,
        "process_variance": 0.1,
        "measurement_variance": 0.1,
    }
    values.update(kwargs)

    with pytest.raises(ValueError, match=message):
        scalar_kalman_step(**values)


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("duration_s", 0.0),
        ("sample_rate_hz", 0.0),
        ("measurement_noise_std_m", -0.1),
    ],
)
def test_invalid_simulation_config_is_rejected(
    field: str, value: float
) -> None:
    with pytest.raises(ValueError):
        simulate_measurements(SimulationConfig(**{field: value}))


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("process_variance", -0.1),
        ("measurement_variance", -0.1),
        ("initial_variance", -0.1),
    ],
)
def test_invalid_kalman_config_is_rejected(field: str, value: float) -> None:
    with pytest.raises(ValueError):
        run_scalar_kalman(np.array([1.0]), KalmanConfig(**{field: value}))

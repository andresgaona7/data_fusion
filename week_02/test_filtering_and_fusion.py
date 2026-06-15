import numpy as np
import pytest

from week_02.filtering_and_fusion import (
    SimulationConfig,
    exponential_low_pass,
    moving_average,
    run_experiment,
    simulate_two_sensors,
    variance_weighted_fusion,
)


def test_moving_average_uses_only_current_and_previous_values() -> None:
    values = np.array([1.0, 3.0, 5.0, 7.0])

    result = moving_average(values, window_size=3)

    np.testing.assert_allclose(result, [1.0, 2.0, 3.0, 5.0])


def test_exponential_filter_matches_recursive_equation() -> None:
    values = np.array([0.0, 10.0, 10.0])

    result = exponential_low_pass(values, alpha=0.5)

    np.testing.assert_allclose(result, [0.0, 5.0, 7.5])


def test_equal_variances_produce_equal_weights() -> None:
    sensor_a = np.array([1.0, 3.0])
    sensor_b = np.array([3.0, 5.0])

    fused, weight_a, weight_b = variance_weighted_fusion(
        sensor_a, sensor_b, sensor_a_variance=4.0, sensor_b_variance=4.0
    )

    assert weight_a == pytest.approx(0.5)
    assert weight_b == pytest.approx(0.5)
    np.testing.assert_allclose(fused, [2.0, 4.0])


def test_lower_variance_sensor_receives_more_weight() -> None:
    fused, weight_a, weight_b = variance_weighted_fusion(
        np.array([0.0]),
        np.array([10.0]),
        sensor_a_variance=1.0,
        sensor_b_variance=9.0,
    )

    assert weight_a == pytest.approx(0.9)
    assert weight_b == pytest.approx(0.1)
    np.testing.assert_allclose(fused, [1.0])


def test_fusion_with_correct_uncertainty_improves_over_noisy_sensor() -> None:
    config = SimulationConfig(seed=21)
    result = run_experiment(
        config,
        window_size=7,
        alpha=0.25,
        estimated_sensor_a_std_m=config.sensor_a_std_m,
        estimated_sensor_b_std_m=config.sensor_b_std_m,
    )
    truth = result.simulation.ground_truth_m
    fused_rmse = np.sqrt(np.mean((result.fused_m - truth) ** 2))
    sensor_b_rmse = np.sqrt(
        np.mean((result.simulation.sensor_b_m - truth) ** 2)
    )

    assert fused_rmse < sensor_b_rmse
    assert result.sensor_a_weight > result.sensor_b_weight


def test_simulation_is_repeatable_for_same_seed() -> None:
    config = SimulationConfig(seed=31)

    first = simulate_two_sensors(config)
    second = simulate_two_sensors(config)

    np.testing.assert_array_equal(first.sensor_a_m, second.sensor_a_m)
    np.testing.assert_array_equal(first.sensor_b_m, second.sensor_b_m)


@pytest.mark.parametrize(
    ("function", "arguments", "message"),
    [
        (moving_average, (np.array([]), 3), "empty"),
        (moving_average, (np.array([1.0]), 0), "positive"),
        (moving_average, (np.array([1.0]), 1.5), "integer"),
        (exponential_low_pass, (np.array([1.0]), 0.0), "greater than 0"),
        (exponential_low_pass, (np.array([1.0]), 1.1), "at most 1"),
    ],
)
def test_filters_reject_invalid_parameters(
    function: object, arguments: tuple[object, ...], message: str
) -> None:
    with pytest.raises(ValueError, match=message):
        function(*arguments)  # type: ignore[operator]


def test_fusion_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="same shape"):
        variance_weighted_fusion(
            np.array([1.0]), np.array([1.0, 2.0]), 1.0, 1.0
        )

    with pytest.raises(ValueError, match="positive"):
        variance_weighted_fusion(
            np.array([1.0]), np.array([2.0]), 0.0, 1.0
        )

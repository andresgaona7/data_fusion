"""Week 2: compare smoothing with variance-weighted sensor fusion."""

from __future__ import annotations

import argparse
import os
from dataclasses import dataclass
from pathlib import Path

_CACHE_ROOT = Path(".cache").resolve()
os.environ.setdefault("MPLCONFIGDIR", str(_CACHE_ROOT / "matplotlib"))
os.environ.setdefault("XDG_CACHE_HOME", str(_CACHE_ROOT))

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


@dataclass(frozen=True)
class SimulationConfig:
    duration_s: float = 20.0
    sample_rate_hz: float = 10.0
    sensor_a_std_m: float = 0.4
    sensor_b_std_m: float = 1.2
    seed: int = 12

    def validate(self) -> None:
        if self.duration_s <= 0:
            raise ValueError("duration_s must be positive")
        if self.sample_rate_hz <= 0:
            raise ValueError("sample_rate_hz must be positive")
        if self.sensor_a_std_m <= 0 or self.sensor_b_std_m <= 0:
            raise ValueError("sensor standard deviations must be positive")


@dataclass(frozen=True)
class SimulationResult:
    time_s: np.ndarray
    ground_truth_m: np.ndarray
    sensor_a_m: np.ndarray
    sensor_b_m: np.ndarray


@dataclass(frozen=True)
class ExperimentResult:
    simulation: SimulationResult
    moving_average_m: np.ndarray
    exponential_filter_m: np.ndarray
    fused_m: np.ndarray
    sensor_a_weight: float
    sensor_b_weight: float


def simulate_two_sensors(config: SimulationConfig) -> SimulationResult:
    """Simulate two unbiased sensors observing the same changing position."""
    config.validate()
    sample_count = int(config.duration_s * config.sample_rate_hz) + 1
    time_s = np.linspace(0.0, config.duration_s, sample_count)

    # The sinusoidal components create changes that expose smoothing delay.
    ground_truth_m = (
        0.35 * time_s
        + 1.8 * np.sin(0.65 * time_s)
        + 0.45 * np.sin(1.8 * time_s)
    )

    rng = np.random.default_rng(config.seed)
    sensor_a_m = ground_truth_m + rng.normal(
        0.0, config.sensor_a_std_m, sample_count
    )
    sensor_b_m = ground_truth_m + rng.normal(
        0.0, config.sensor_b_std_m, sample_count
    )
    return SimulationResult(
        time_s=time_s,
        ground_truth_m=ground_truth_m,
        sensor_a_m=sensor_a_m,
        sensor_b_m=sensor_b_m,
    )


def moving_average(values: np.ndarray, window_size: int) -> np.ndarray:
    """Return a causal moving average with a shorter startup window."""
    values = _one_dimensional_nonempty(values)
    if isinstance(window_size, bool) or not isinstance(
        window_size, (int, np.integer)
    ):
        raise ValueError("window_size must be an integer")
    if window_size <= 0:
        raise ValueError("window_size must be positive")

    cumulative_sum = np.cumsum(values, dtype=float)
    result = np.empty_like(values, dtype=float)
    for index in range(values.size):
        start = max(0, index - window_size + 1)
        total = cumulative_sum[index]
        if start > 0:
            total -= cumulative_sum[start - 1]
        result[index] = total / (index - start + 1)
    return result


def exponential_low_pass(values: np.ndarray, alpha: float) -> np.ndarray:
    """Return causal exponential smoothing; larger alpha tracks faster."""
    values = _one_dimensional_nonempty(values)
    if not 0 < alpha <= 1:
        raise ValueError("alpha must be greater than 0 and at most 1")

    result = np.empty_like(values, dtype=float)
    result[0] = values[0]
    for index in range(1, values.size):
        result[index] = alpha * values[index] + (1 - alpha) * result[index - 1]
    return result


def variance_weighted_fusion(
    sensor_a: np.ndarray,
    sensor_b: np.ndarray,
    sensor_a_variance: float,
    sensor_b_variance: float,
) -> tuple[np.ndarray, float, float]:
    """Fuse independent measurements using normalized inverse variances."""
    sensor_a = _one_dimensional_nonempty(sensor_a)
    sensor_b = _one_dimensional_nonempty(sensor_b)
    if sensor_a.shape != sensor_b.shape:
        raise ValueError("sensor arrays must have the same shape")
    if sensor_a_variance <= 0 or sensor_b_variance <= 0:
        raise ValueError("sensor variances must be positive")

    inverse_a = 1.0 / sensor_a_variance
    inverse_b = 1.0 / sensor_b_variance
    total_information = inverse_a + inverse_b
    weight_a = inverse_a / total_information
    weight_b = inverse_b / total_information
    fused = weight_a * sensor_a + weight_b * sensor_b
    return fused, weight_a, weight_b


def root_mean_squared_error(
    estimate: np.ndarray, reference: np.ndarray
) -> float:
    estimate = np.asarray(estimate, dtype=float)
    reference = np.asarray(reference, dtype=float)
    if estimate.shape != reference.shape:
        raise ValueError("estimate and reference must have the same shape")
    if estimate.size == 0:
        raise ValueError("cannot calculate RMSE for empty arrays")
    return float(np.sqrt(np.mean((estimate - reference) ** 2)))


def run_experiment(
    config: SimulationConfig,
    window_size: int,
    alpha: float,
    estimated_sensor_a_std_m: float,
    estimated_sensor_b_std_m: float,
) -> ExperimentResult:
    """Run filters and fusion using declared, possibly incorrect uncertainty."""
    if estimated_sensor_a_std_m <= 0 or estimated_sensor_b_std_m <= 0:
        raise ValueError("estimated standard deviations must be positive")

    simulation = simulate_two_sensors(config)
    moving_average_m = moving_average(simulation.sensor_a_m, window_size)
    exponential_filter_m = exponential_low_pass(simulation.sensor_a_m, alpha)
    fused_m, weight_a, weight_b = variance_weighted_fusion(
        simulation.sensor_a_m,
        simulation.sensor_b_m,
        estimated_sensor_a_std_m**2,
        estimated_sensor_b_std_m**2,
    )
    return ExperimentResult(
        simulation=simulation,
        moving_average_m=moving_average_m,
        exponential_filter_m=exponential_filter_m,
        fused_m=fused_m,
        sensor_a_weight=weight_a,
        sensor_b_weight=weight_b,
    )


def save_plot(result: ExperimentResult, output_path: Path) -> None:
    """Plot raw sensors, smoothed estimates, fusion, and their errors."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    simulation = result.simulation
    figure, (estimate_axis, error_axis) = plt.subplots(
        2, 1, figsize=(11, 8), sharex=True, constrained_layout=True
    )

    estimate_axis.plot(
        simulation.time_s,
        simulation.ground_truth_m,
        color="black",
        linewidth=2.2,
        label="Ground truth",
    )
    estimate_axis.scatter(
        simulation.time_s,
        simulation.sensor_a_m,
        s=10,
        alpha=0.35,
        color="tab:blue",
        label="Sensor A",
    )
    estimate_axis.scatter(
        simulation.time_s,
        simulation.sensor_b_m,
        s=10,
        alpha=0.25,
        color="tab:orange",
        label="Sensor B",
    )
    estimate_axis.plot(
        simulation.time_s,
        result.moving_average_m,
        color="tab:green",
        label="Moving average of A",
    )
    estimate_axis.plot(
        simulation.time_s,
        result.exponential_filter_m,
        color="tab:purple",
        label="Exponential filter of A",
    )
    estimate_axis.plot(
        simulation.time_s,
        result.fused_m,
        color="yellow",
        linewidth=1.6,
        label="Variance-weighted fusion",
    )
    estimate_axis.set_title("Week 2: Smoothing and Sensor Fusion")
    estimate_axis.set_ylabel("Position (m)")
    estimate_axis.grid(alpha=0.25)
    estimate_axis.legend(ncol=2)

    error_axis.axhline(0.0, color="black", linewidth=1)
    error_axis.plot(
        simulation.time_s,
        result.moving_average_m - simulation.ground_truth_m,
        color="tab:green",
        label="Moving-average error",
    )
    error_axis.plot(
        simulation.time_s,
        result.exponential_filter_m - simulation.ground_truth_m,
        color="tab:purple",
        label="Exponential-filter error",
    )
    error_axis.plot(
        simulation.time_s,
        result.fused_m - simulation.ground_truth_m,
        color="yellow",
        label="Fusion error",
    )
    error_axis.set_xlabel("Time (s)")
    error_axis.set_ylabel("Error (m)")
    error_axis.grid(alpha=0.25)
    error_axis.legend()

    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def _one_dimensional_nonempty(values: np.ndarray) -> np.ndarray:
    values = np.asarray(values, dtype=float)
    if values.ndim != 1:
        raise ValueError("values must be a one-dimensional array")
    if values.size == 0:
        raise ValueError("values cannot be empty")
    return values


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Compare smoothing with variance-weighted sensor fusion."
    )
    parser.add_argument("--window-size", type=int, default=7)
    parser.add_argument("--alpha", type=float, default=0.25)
    parser.add_argument("--sensor-a-std", type=float, default=0.4)
    parser.add_argument("--sensor-b-std", type=float, default=1.2)
    parser.add_argument("--estimated-a-std", type=float, default=None)
    parser.add_argument("--estimated-b-std", type=float, default=None)
    parser.add_argument("--seed", type=int, default=12)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_02/artifacts/filtering_and_fusion.png"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config = SimulationConfig(
        sensor_a_std_m=args.sensor_a_std,
        sensor_b_std_m=args.sensor_b_std,
        seed=args.seed,
    )
    estimated_a_std = (
        args.sensor_a_std
        if args.estimated_a_std is None
        else args.estimated_a_std
    )
    estimated_b_std = (
        args.sensor_b_std
        if args.estimated_b_std is None
        else args.estimated_b_std
    )
    result = run_experiment(
        config,
        window_size=args.window_size,
        alpha=args.alpha,
        estimated_sensor_a_std_m=estimated_a_std,
        estimated_sensor_b_std_m=estimated_b_std,
    )
    simulation = result.simulation
    metrics = {
        "Sensor A": root_mean_squared_error(
            simulation.sensor_a_m, simulation.ground_truth_m
        ),
        "Sensor B": root_mean_squared_error(
            simulation.sensor_b_m, simulation.ground_truth_m
        ),
        "Moving average": root_mean_squared_error(
            result.moving_average_m, simulation.ground_truth_m
        ),
        "Exponential filter": root_mean_squared_error(
            result.exponential_filter_m, simulation.ground_truth_m
        ),
        "Weighted fusion": root_mean_squared_error(
            result.fused_m, simulation.ground_truth_m
        ),
    }
    save_plot(result, args.output)

    print(
        "Fusion weights: "
        f"sensor A={result.sensor_a_weight:.3f}, "
        f"sensor B={result.sensor_b_weight:.3f}"
    )
    for name, rmse in metrics.items():
        print(f"{name} RMSE: {rmse:.3f} m")
    print(f"Plot saved to: {args.output}")


if __name__ == "__main__":
    main()

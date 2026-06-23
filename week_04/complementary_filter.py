"""Week 4: uncertainty propagation and complementary filtering."""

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
    duration_s: float = 24.0
    fast_rate_hz: float = 20.0
    absolute_rate_hz: float = 1.0
    velocity_noise_std_mps: float = 0.05
    velocity_bias_mps: float = 0.04
    absolute_noise_std_m: float = 0.35
    absolute_position_bias_m: float = 0.0
    timestamp_offset_s: float = 0.0
    seed: int = 41

    def validate(self) -> None:
        if self.duration_s <= 0:
            raise ValueError("duration_s must be positive")
        if self.fast_rate_hz <= 0:
            raise ValueError("fast_rate_hz must be positive")
        if self.absolute_rate_hz <= 0:
            raise ValueError("absolute_rate_hz must be positive")
        if self.absolute_rate_hz > self.fast_rate_hz:
            raise ValueError("absolute_rate_hz cannot exceed fast_rate_hz")
        if self.velocity_noise_std_mps < 0:
            raise ValueError("velocity_noise_std_mps cannot be negative")
        if self.absolute_noise_std_m < 0:
            raise ValueError("absolute_noise_std_m cannot be negative")


@dataclass(frozen=True)
class SimulationResult:
    time_s: np.ndarray
    true_position_m: np.ndarray
    true_velocity_mps: np.ndarray
    measured_velocity_mps: np.ndarray
    absolute_time_s: np.ndarray
    absolute_position_m: np.ndarray
    absolute_source_time_s: np.ndarray


@dataclass(frozen=True)
class FilterResult:
    dead_reckoning_m: np.ndarray
    complementary_m: np.ndarray
    update_indices: np.ndarray
    position_std_m: np.ndarray
    velocity_std_mps: np.ndarray
    position_velocity_correlation: np.ndarray


@dataclass(frozen=True)
class ExperimentResult:
    simulation: SimulationResult
    filter_result: FilterResult
    alpha: float


def velocity_profile(time_s: np.ndarray) -> np.ndarray:
    """Create smooth velocity changes for a one-dimensional robot."""
    time_s = _one_dimensional_nonempty(time_s)
    return (
        1.0
        + 0.45 * np.sin(0.45 * time_s)
        + 0.25 * np.sin(1.15 * time_s)
    )


def integrate_velocity(
    velocity_mps: np.ndarray, dt_s: float, initial_position_m: float = 0.0
) -> np.ndarray:
    """Integrate velocity with the trapezoidal rule."""
    velocity_mps = _one_dimensional_nonempty(velocity_mps)
    if dt_s <= 0:
        raise ValueError("dt_s must be positive")

    position_m = np.empty_like(velocity_mps)
    position_m[0] = initial_position_m
    for index in range(1, velocity_mps.size):
        position_m[index] = (
            position_m[index - 1]
            + 0.5 * (velocity_mps[index - 1] + velocity_mps[index]) * dt_s
        )
    return position_m


def simulate_sensors(config: SimulationConfig) -> SimulationResult:
    """Simulate fast relative velocity and slow absolute position sensors."""
    config.validate()
    dt_s = 1.0 / config.fast_rate_hz
    sample_count = int(config.duration_s * config.fast_rate_hz) + 1
    time_s = np.linspace(0.0, config.duration_s, sample_count)
    true_velocity_mps = velocity_profile(time_s)
    true_position_m = integrate_velocity(true_velocity_mps, dt_s)

    rng = np.random.default_rng(config.seed)
    measured_velocity_mps = (
        true_velocity_mps
        + config.velocity_bias_mps
        + rng.normal(0.0, config.velocity_noise_std_mps, sample_count)
    )

    absolute_step = max(1, int(round(config.fast_rate_hz / config.absolute_rate_hz)))
    absolute_indices = np.arange(0, sample_count, absolute_step)
    absolute_source_time_s = time_s[absolute_indices]
    absolute_time_s = absolute_source_time_s + config.timestamp_offset_s
    absolute_position_m = (
        true_position_m[absolute_indices]
        + config.absolute_position_bias_m
        + rng.normal(0.0, config.absolute_noise_std_m, absolute_indices.size)
    )

    return SimulationResult(
        time_s=time_s,
        true_position_m=true_position_m,
        true_velocity_mps=true_velocity_mps,
        measured_velocity_mps=measured_velocity_mps,
        absolute_time_s=absolute_time_s,
        absolute_position_m=absolute_position_m,
        absolute_source_time_s=absolute_source_time_s,
    )


def propagate_covariance(
    initial_covariance: np.ndarray,
    dt_s: float,
    steps: int,
    acceleration_process_std_mps2: float,
) -> np.ndarray:
    """Propagate [position, velocity] covariance through a constant-velocity model."""
    covariance = np.asarray(initial_covariance, dtype=float)
    if covariance.shape != (2, 2):
        raise ValueError("initial_covariance must have shape (2, 2)")
    if dt_s <= 0:
        raise ValueError("dt_s must be positive")
    if steps <= 0:
        raise ValueError("steps must be positive")
    if acceleration_process_std_mps2 < 0:
        raise ValueError("acceleration_process_std_mps2 cannot be negative")

    transition = np.array([[1.0, dt_s], [0.0, 1.0]])
    acceleration_input = np.array([[0.5 * dt_s**2], [dt_s]])
    process_noise = (
        acceleration_process_std_mps2**2
        * acceleration_input
        @ acceleration_input.T
    )

    covariances = np.empty((steps, 2, 2))
    covariances[0] = covariance
    for index in range(1, steps):
        covariance = transition @ covariance @ transition.T + process_noise
        covariance = 0.5 * (covariance + covariance.T)
        covariances[index] = covariance
    return covariances


def complementary_filter(
    time_s: np.ndarray,
    measured_velocity_mps: np.ndarray,
    absolute_time_s: np.ndarray,
    absolute_position_m: np.ndarray,
    alpha: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Fuse fast velocity dead reckoning with slow absolute position updates."""
    time_s = _one_dimensional_nonempty(time_s)
    measured_velocity_mps = _one_dimensional_nonempty(measured_velocity_mps)
    absolute_time_s = _one_dimensional_nonempty(absolute_time_s)
    absolute_position_m = _one_dimensional_nonempty(absolute_position_m)
    if time_s.shape != measured_velocity_mps.shape:
        raise ValueError("time and velocity arrays must have the same shape")
    if absolute_time_s.shape != absolute_position_m.shape:
        raise ValueError("absolute time and position arrays must have the same shape")
    if time_s.size < 2:
        raise ValueError("at least two fast samples are required")
    if not 0 <= alpha <= 1:
        raise ValueError("alpha must be between 0 and 1")

    estimate_m = np.empty_like(time_s)
    estimate_m[0] = absolute_position_m[0]
    update_indices: list[int] = [0]
    absolute_by_index: dict[int, list[float]] = {}
    for measurement_time_s, measurement_m in zip(
        absolute_time_s, absolute_position_m
    ):
        nearest_index = int(np.argmin(np.abs(time_s - measurement_time_s)))
        if abs(time_s[nearest_index] - measurement_time_s) <= _half_sample_period(time_s):
            absolute_by_index.setdefault(nearest_index, []).append(float(measurement_m))

    for index in range(1, time_s.size):
        dt_s = time_s[index] - time_s[index - 1]
        predicted_m = (
            estimate_m[index - 1]
            + 0.5
            * (measured_velocity_mps[index - 1] + measured_velocity_mps[index])
            * dt_s
        )
        if index in absolute_by_index:
            absolute_m = float(np.mean(absolute_by_index[index]))
            estimate_m[index] = alpha * predicted_m + (1 - alpha) * absolute_m
            update_indices.append(index)
        else:
            estimate_m[index] = predicted_m

    dead_reckoning_m = integrate_velocity(
        measured_velocity_mps,
        time_s[1] - time_s[0],
        initial_position_m=absolute_position_m[0],
    )
    return dead_reckoning_m, estimate_m, np.asarray(update_indices, dtype=int)


def run_experiment(
    config: SimulationConfig,
    alpha: float,
    initial_position_std_m: float = 0.25,
    initial_velocity_std_mps: float = 0.10,
    acceleration_process_std_mps2: float = 0.18,
) -> ExperimentResult:
    """Run simulation, uncertainty propagation, and complementary filtering."""
    if initial_position_std_m < 0 or initial_velocity_std_mps < 0:
        raise ValueError("initial standard deviations cannot be negative")
    simulation = simulate_sensors(config)
    dt_s = 1.0 / config.fast_rate_hz
    initial_covariance = np.diag(
        [initial_position_std_m**2, initial_velocity_std_mps**2]
    )
    covariances = propagate_covariance(
        initial_covariance,
        dt_s,
        simulation.time_s.size,
        acceleration_process_std_mps2,
    )
    dead_reckoning_m, complementary_m, update_indices = complementary_filter(
        simulation.time_s,
        simulation.measured_velocity_mps,
        simulation.absolute_time_s,
        simulation.absolute_position_m,
        alpha,
    )
    position_std_m = np.sqrt(covariances[:, 0, 0])
    velocity_std_mps = np.sqrt(covariances[:, 1, 1])
    denominator = position_std_m * velocity_std_mps
    correlation = np.divide(
        covariances[:, 0, 1],
        denominator,
        out=np.zeros_like(position_std_m),
        where=denominator > 0,
    )
    return ExperimentResult(
        simulation=simulation,
        filter_result=FilterResult(
            dead_reckoning_m=dead_reckoning_m,
            complementary_m=complementary_m,
            update_indices=update_indices,
            position_std_m=position_std_m,
            velocity_std_mps=velocity_std_mps,
            position_velocity_correlation=correlation,
        ),
        alpha=alpha,
    )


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


def save_plot(result: ExperimentResult, output_path: Path) -> None:
    """Save position, error, uncertainty, and correlation plots."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    simulation = result.simulation
    filter_result = result.filter_result

    figure, axes = plt.subplots(
        4, 1, figsize=(11, 12), sharex=True, constrained_layout=True
    )
    position_axis, error_axis, uncertainty_axis, correlation_axis = axes

    position_axis.plot(
        simulation.time_s,
        simulation.true_position_m,
        color="black",
        linewidth=2.2,
        label="True position",
    )
    position_axis.plot(
        simulation.time_s,
        filter_result.dead_reckoning_m,
        color="tab:blue",
        label="Velocity dead reckoning",
    )
    position_axis.plot(
        simulation.time_s,
        filter_result.complementary_m,
        color="tab:red",
        label=f"Complementary filter (alpha={result.alpha:.2f})",
    )
    position_axis.scatter(
        simulation.absolute_time_s,
        simulation.absolute_position_m,
        s=24,
        alpha=0.6,
        color="tab:green",
        label="Absolute position sensor",
    )
    position_axis.set_title("Week 4: Complementary Filtering and Uncertainty")
    position_axis.set_ylabel("Position (m)")
    position_axis.grid(alpha=0.25)
    position_axis.legend(ncol=2)

    error_axis.axhline(0.0, color="black", linewidth=1)
    error_axis.plot(
        simulation.time_s,
        filter_result.dead_reckoning_m - simulation.true_position_m,
        color="tab:blue",
        label="Dead-reckoning error",
    )
    error_axis.plot(
        simulation.time_s,
        filter_result.complementary_m - simulation.true_position_m,
        color="tab:red",
        label="Complementary-filter error",
    )
    error_axis.set_ylabel("Position error (m)")
    error_axis.grid(alpha=0.25)
    error_axis.legend()

    uncertainty_axis.plot(
        simulation.time_s,
        filter_result.position_std_m,
        color="tab:purple",
        label="Position std from propagation",
    )
    uncertainty_axis.plot(
        simulation.time_s,
        filter_result.velocity_std_mps,
        color="tab:orange",
        label="Velocity std from propagation",
    )
    uncertainty_axis.set_ylabel("Std dev")
    uncertainty_axis.grid(alpha=0.25)
    uncertainty_axis.legend()

    correlation_axis.plot(
        simulation.time_s,
        filter_result.position_velocity_correlation,
        color="tab:brown",
        label="Position-velocity correlation",
    )
    correlation_axis.set_xlabel("Time (s)")
    correlation_axis.set_ylabel("Correlation")
    correlation_axis.set_ylim(-1.05, 1.05)
    correlation_axis.grid(alpha=0.25)
    correlation_axis.legend()

    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def _half_sample_period(time_s: np.ndarray) -> float:
    if time_s.size < 2:
        return 0.0
    return 0.5 * float(np.median(np.diff(time_s)))


def _one_dimensional_nonempty(values: np.ndarray) -> np.ndarray:
    values = np.asarray(values, dtype=float)
    if values.ndim != 1:
        raise ValueError("values must be a one-dimensional array")
    if values.size == 0:
        raise ValueError("values cannot be empty")
    return values


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Fuse fast relative velocity with slow absolute position."
    )
    parser.add_argument("--alpha", type=float, default=0.85)
    parser.add_argument("--absolute-rate", type=float, default=1.0)
    parser.add_argument("--velocity-bias", type=float, default=0.04)
    parser.add_argument("--absolute-bias", type=float, default=0.0)
    parser.add_argument("--timestamp-offset", type=float, default=0.0)
    parser.add_argument("--seed", type=int, default=41)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_04/artifacts/complementary_filter.png"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config = SimulationConfig(
        absolute_rate_hz=args.absolute_rate,
        velocity_bias_mps=args.velocity_bias,
        absolute_position_bias_m=args.absolute_bias,
        timestamp_offset_s=args.timestamp_offset,
        seed=args.seed,
    )
    result = run_experiment(config, alpha=args.alpha)
    simulation = result.simulation
    filter_result = result.filter_result

    dead_reckoning_rmse = root_mean_squared_error(
        filter_result.dead_reckoning_m,
        simulation.true_position_m,
    )
    complementary_rmse = root_mean_squared_error(
        filter_result.complementary_m,
        simulation.true_position_m,
    )
    save_plot(result, args.output)

    print(f"Alpha: {result.alpha:.3f}")
    print(f"Absolute updates used: {filter_result.update_indices.size}")
    print(f"Dead-reckoning RMSE: {dead_reckoning_rmse:.3f} m")
    print(f"Complementary-filter RMSE: {complementary_rmse:.3f} m")
    print(
        "Final position errors: "
        f"dead reckoning={filter_result.dead_reckoning_m[-1] - simulation.true_position_m[-1]:.3f} m, "
        f"complementary={filter_result.complementary_m[-1] - simulation.true_position_m[-1]:.3f} m"
    )
    print(
        "Final propagated std: "
        f"position={filter_result.position_std_m[-1]:.3f} m, "
        f"velocity={filter_result.velocity_std_mps[-1]:.3f} m/s"
    )
    print(f"Plot saved to: {args.output}")


if __name__ == "__main__":
    main()

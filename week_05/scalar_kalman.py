"""Week 5: scalar Kalman filter prediction and correction."""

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
    duration_s: float = 30.0
    sample_rate_hz: float = 5.0
    measurement_noise_std_m: float = 0.85
    seed: int = 52

    def validate(self) -> None:
        if self.duration_s <= 0:
            raise ValueError("duration_s must be positive")
        if self.sample_rate_hz <= 0:
            raise ValueError("sample_rate_hz must be positive")
        if self.measurement_noise_std_m < 0:
            raise ValueError("measurement_noise_std_m cannot be negative")


@dataclass(frozen=True)
class KalmanConfig:
    process_variance: float = 0.04
    measurement_variance: float = 0.85**2
    initial_estimate_m: float = 0.0
    initial_variance: float = 4.0

    def validate(self) -> None:
        if self.process_variance < 0:
            raise ValueError("process_variance cannot be negative")
        if self.measurement_variance < 0:
            raise ValueError("measurement_variance cannot be negative")
        if self.initial_variance < 0:
            raise ValueError("initial_variance cannot be negative")


@dataclass(frozen=True)
class SimulationResult:
    time_s: np.ndarray
    true_position_m: np.ndarray
    measurements_m: np.ndarray


@dataclass(frozen=True)
class KalmanStep:
    prior_estimate_m: float
    prior_variance: float
    innovation_m: float
    innovation_variance: float
    kalman_gain: float
    posterior_estimate_m: float
    posterior_variance: float


@dataclass(frozen=True)
class KalmanResult:
    prior_estimate_m: np.ndarray
    prior_variance: np.ndarray
    innovation_m: np.ndarray
    innovation_variance: np.ndarray
    kalman_gain: np.ndarray
    posterior_estimate_m: np.ndarray
    posterior_variance: np.ndarray


@dataclass(frozen=True)
class ExperimentResult:
    simulation: SimulationResult
    kalman: KalmanResult
    config: KalmanConfig


def true_position_profile(time_s: np.ndarray) -> np.ndarray:
    """Generate a scalar position that changes but remains smooth."""
    time_s = _one_dimensional_nonempty(time_s)
    return (
        0.18 * time_s
        + 1.7 * np.sin(0.38 * time_s)
        + 0.35 * np.sin(1.1 * time_s)
    )


def simulate_measurements(config: SimulationConfig) -> SimulationResult:
    """Simulate noisy scalar position measurements."""
    config.validate()
    sample_count = int(config.duration_s * config.sample_rate_hz) + 1
    time_s = np.linspace(0.0, config.duration_s, sample_count)
    true_position_m = true_position_profile(time_s)
    rng = np.random.default_rng(config.seed)
    measurements_m = true_position_m + rng.normal(
        0.0,
        config.measurement_noise_std_m,
        sample_count,
    )
    return SimulationResult(
        time_s=time_s,
        true_position_m=true_position_m,
        measurements_m=measurements_m,
    )


def scalar_kalman_step(
    posterior_estimate_m: float,
    posterior_variance: float,
    measurement_m: float,
    process_variance: float,
    measurement_variance: float,
) -> KalmanStep:
    """Run one scalar random-walk Kalman prediction and correction."""
    if posterior_variance < 0:
        raise ValueError("posterior_variance cannot be negative")
    if process_variance < 0:
        raise ValueError("process_variance cannot be negative")
    if measurement_variance < 0:
        raise ValueError("measurement_variance cannot be negative")

    prior_estimate_m = posterior_estimate_m
    prior_variance = posterior_variance + process_variance
    innovation_m = measurement_m - prior_estimate_m
    innovation_variance = prior_variance + measurement_variance
    if innovation_variance <= 0:
        raise ValueError("innovation_variance must be positive")

    kalman_gain = prior_variance / innovation_variance
    posterior_estimate_m = prior_estimate_m + kalman_gain * innovation_m
    posterior_variance = (1.0 - kalman_gain) * prior_variance
    return KalmanStep(
        prior_estimate_m=prior_estimate_m,
        prior_variance=prior_variance,
        innovation_m=innovation_m,
        innovation_variance=innovation_variance,
        kalman_gain=kalman_gain,
        posterior_estimate_m=posterior_estimate_m,
        posterior_variance=posterior_variance,
    )


def run_scalar_kalman(
    measurements_m: np.ndarray,
    config: KalmanConfig,
) -> KalmanResult:
    """Run a scalar Kalman filter over all measurements."""
    measurements_m = _one_dimensional_nonempty(measurements_m)
    config.validate()

    prior_estimate_m = np.empty_like(measurements_m)
    prior_variance = np.empty_like(measurements_m)
    innovation_m = np.empty_like(measurements_m)
    innovation_variance = np.empty_like(measurements_m)
    kalman_gain = np.empty_like(measurements_m)
    posterior_estimate_m = np.empty_like(measurements_m)
    posterior_variance = np.empty_like(measurements_m)

    estimate_m = config.initial_estimate_m
    variance = config.initial_variance
    for index, measurement_m in enumerate(measurements_m):
        step = scalar_kalman_step(
            estimate_m,
            variance,
            float(measurement_m),
            config.process_variance,
            config.measurement_variance,
        )
        prior_estimate_m[index] = step.prior_estimate_m
        prior_variance[index] = step.prior_variance
        innovation_m[index] = step.innovation_m
        innovation_variance[index] = step.innovation_variance
        kalman_gain[index] = step.kalman_gain
        posterior_estimate_m[index] = step.posterior_estimate_m
        posterior_variance[index] = step.posterior_variance
        estimate_m = step.posterior_estimate_m
        variance = step.posterior_variance

    return KalmanResult(
        prior_estimate_m=prior_estimate_m,
        prior_variance=prior_variance,
        innovation_m=innovation_m,
        innovation_variance=innovation_variance,
        kalman_gain=kalman_gain,
        posterior_estimate_m=posterior_estimate_m,
        posterior_variance=posterior_variance,
    )


def run_experiment(
    simulation_config: SimulationConfig,
    kalman_config: KalmanConfig,
) -> ExperimentResult:
    simulation = simulate_measurements(simulation_config)
    kalman = run_scalar_kalman(simulation.measurements_m, kalman_config)
    return ExperimentResult(
        simulation=simulation,
        kalman=kalman,
        config=kalman_config,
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
    """Save prior, posterior, innovation, gain, and variance plots."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    simulation = result.simulation
    kalman = result.kalman
    posterior_std = np.sqrt(kalman.posterior_variance)

    figure, axes = plt.subplots(
        4, 1, figsize=(11, 12), sharex=True, constrained_layout=True
    )
    estimate_axis, innovation_axis, gain_axis, variance_axis = axes

    estimate_axis.plot(
        simulation.time_s,
        simulation.true_position_m,
        color="black",
        linewidth=2.2,
        label="True position",
    )
    estimate_axis.scatter(
        simulation.time_s,
        simulation.measurements_m,
        color="tab:orange",
        s=14,
        alpha=0.45,
        label="Measurement",
    )
    estimate_axis.plot(
        simulation.time_s,
        kalman.prior_estimate_m,
        color="tab:purple",
        alpha=0.75,
        label="Prior estimate",
    )
    estimate_axis.plot(
        simulation.time_s,
        kalman.posterior_estimate_m,
        color="tab:blue",
        linewidth=1.8,
        label="Posterior estimate",
    )
    estimate_axis.fill_between(
        simulation.time_s,
        kalman.posterior_estimate_m - 2.0 * posterior_std,
        kalman.posterior_estimate_m + 2.0 * posterior_std,
        color="tab:blue",
        alpha=0.15,
        label="Posterior +/- 2 std",
    )
    estimate_axis.set_title("Week 5: Scalar Kalman Filter")
    estimate_axis.set_ylabel("Position (m)")
    estimate_axis.grid(alpha=0.25)
    estimate_axis.legend(ncol=2)

    innovation_axis.axhline(0.0, color="black", linewidth=1)
    innovation_axis.plot(
        simulation.time_s,
        kalman.innovation_m,
        color="tab:red",
        label="Innovation = measurement - prior",
    )
    innovation_axis.set_ylabel("Innovation (m)")
    innovation_axis.grid(alpha=0.25)
    innovation_axis.legend()

    gain_axis.plot(
        simulation.time_s,
        kalman.kalman_gain,
        color="tab:green",
        label="Kalman gain",
    )
    gain_axis.set_ylabel("Gain")
    gain_axis.set_ylim(-0.02, 1.02)
    gain_axis.grid(alpha=0.25)
    gain_axis.legend()

    variance_axis.plot(
        simulation.time_s,
        kalman.prior_variance,
        color="tab:purple",
        label="Prior variance",
    )
    variance_axis.plot(
        simulation.time_s,
        kalman.posterior_variance,
        color="tab:blue",
        label="Posterior variance",
    )
    variance_axis.set_xlabel("Time (s)")
    variance_axis.set_ylabel("Variance")
    variance_axis.grid(alpha=0.25)
    variance_axis.legend()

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
        description="Run a scalar random-walk Kalman filter."
    )
    parser.add_argument("--process-variance", type=float, default=0.04)
    parser.add_argument("--measurement-variance", type=float, default=0.85**2)
    parser.add_argument("--initial-variance", type=float, default=4.0)
    parser.add_argument("--initial-estimate", type=float, default=0.0)
    parser.add_argument("--measurement-noise-std", type=float, default=0.85)
    parser.add_argument("--seed", type=int, default=52)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_05/artifacts/scalar_kalman.png"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    simulation_config = SimulationConfig(
        measurement_noise_std_m=args.measurement_noise_std,
        seed=args.seed,
    )
    kalman_config = KalmanConfig(
        process_variance=args.process_variance,
        measurement_variance=args.measurement_variance,
        initial_estimate_m=args.initial_estimate,
        initial_variance=args.initial_variance,
    )
    result = run_experiment(simulation_config, kalman_config)
    simulation = result.simulation
    kalman = result.kalman
    measurement_rmse = root_mean_squared_error(
        simulation.measurements_m,
        simulation.true_position_m,
    )
    prior_rmse = root_mean_squared_error(
        kalman.prior_estimate_m,
        simulation.true_position_m,
    )
    posterior_rmse = root_mean_squared_error(
        kalman.posterior_estimate_m,
        simulation.true_position_m,
    )
    save_plot(result, args.output)

    print(f"Q process variance: {kalman_config.process_variance:.4f}")
    print(f"R measurement variance: {kalman_config.measurement_variance:.4f}")
    print(f"Initial P variance: {kalman_config.initial_variance:.4f}")
    print(f"Measurement RMSE: {measurement_rmse:.3f} m")
    print(f"Prior estimate RMSE: {prior_rmse:.3f} m")
    print(f"Posterior estimate RMSE: {posterior_rmse:.3f} m")
    print(f"Mean Kalman gain: {float(np.mean(kalman.kalman_gain)):.3f}")
    print(f"Final Kalman gain: {kalman.kalman_gain[-1]:.3f}")
    print(f"Final posterior variance: {kalman.posterior_variance[-1]:.4f}")
    print(f"Plot saved to: {args.output}")


if __name__ == "__main__":
    main()

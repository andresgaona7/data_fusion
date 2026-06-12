"""Week 1: simulate and visualize common position-sensor errors."""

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
    velocity_mps: float = 1.0
    noise_std_m: float = 0.35
    bias_m: float = 0.75
    drift_mps: float = 0.05
    outlier_probability: float = 0.02
    outlier_std_m: float = 4.0
    seed: int = 3

    def validate(self) -> None:
        if self.duration_s <= 0:
            raise ValueError("duration_s must be positive")
        if self.sample_rate_hz <= 0:
            raise ValueError("sample_rate_hz must be positive")
        if self.noise_std_m < 0:
            raise ValueError("noise_std_m cannot be negative")
        if self.outlier_std_m < 0:
            raise ValueError("outlier_std_m cannot be negative")
        if not 0 <= self.outlier_probability <= 1:
            raise ValueError("outlier_probability must be between 0 and 1")


@dataclass(frozen=True)
class SimulationResult:
    time_s: np.ndarray
    ground_truth_m: np.ndarray
    measurements_m: np.ndarray
    random_noise_m: np.ndarray
    drift_m: np.ndarray
    outliers_m: np.ndarray

    @property
    def errors_m(self) -> np.ndarray:
        return self.measurements_m - self.ground_truth_m


def simulate_position_sensor(config: SimulationConfig) -> SimulationResult:
    """Return ground truth and measurements from a configurable 1D sensor."""
    config.validate()
    sample_count = int(config.duration_s * config.sample_rate_hz) + 1
    time_s = np.linspace(0.0, config.duration_s, sample_count)
    ground_truth_m = config.velocity_mps * time_s

    rng = np.random.default_rng(config.seed)
    random_noise_m = rng.normal(0.0, config.noise_std_m, sample_count)
    drift_m = config.drift_mps * time_s
    outlier_mask = rng.random(sample_count) < config.outlier_probability
    outliers_m = np.zeros(sample_count)
    outliers_m[outlier_mask] = rng.normal(
        0.0, config.outlier_std_m, np.count_nonzero(outlier_mask)
    )

    measurements_m = (
        ground_truth_m
        + random_noise_m
        + config.bias_m
        + drift_m
        + outliers_m
    )
    return SimulationResult(
        time_s=time_s,
        ground_truth_m=ground_truth_m,
        measurements_m=measurements_m,
        random_noise_m=random_noise_m,
        drift_m=drift_m,
        outliers_m=outliers_m,
    )


def root_mean_squared_error(
    estimate: np.ndarray, reference: np.ndarray
) -> float:
    """Calculate RMSE between arrays with matching, non-empty shapes."""
    estimate = np.asarray(estimate, dtype=float)
    reference = np.asarray(reference, dtype=float)
    if estimate.shape != reference.shape:
        raise ValueError("estimate and reference must have the same shape")
    if estimate.size == 0:
        raise ValueError("cannot calculate RMSE for empty arrays")
    return float(np.sqrt(np.mean((estimate - reference) ** 2)))


def save_plot(result: SimulationResult, output_path: Path) -> None:
    """Save measurements and measurement error in a single figure."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure, (position_axis, error_axis) = plt.subplots(
        2, 1, figsize=(10, 7), sharex=True, constrained_layout=True
    )

    position_axis.plot(
        result.time_s,
        result.ground_truth_m,
        color="black",
        linewidth=2,
        label="Ground truth",
    )
    position_axis.scatter(
        result.time_s,
        result.measurements_m,
        color="tab:blue",
        s=12,
        alpha=0.7,
        label="Sensor measurement",
    )
    position_axis.set_ylabel("Position (m)")
    position_axis.set_title("Week 1: 1D Position Sensor")
    position_axis.grid(alpha=0.25)
    position_axis.legend()

    error_axis.axhline(0.0, color="black", linewidth=1)
    error_axis.plot(result.time_s, result.errors_m, color="tab:red")
    error_axis.set_xlabel("Time (s)")
    error_axis.set_ylabel("Error (m)")
    error_axis.grid(alpha=0.25)

    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Simulate noise, bias, drift, and outliers in a 1D sensor."
    )
    parser.add_argument("--noise-std", type=float, default=0.35)
    parser.add_argument("--bias", type=float, default=0.75)
    parser.add_argument("--drift", type=float, default=0.05)
    parser.add_argument("--outlier-probability", type=float, default=0.02)
    parser.add_argument("--seed", type=int, default=3)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_01/artifacts/sensor_noise.png"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config = SimulationConfig(
        noise_std_m=args.noise_std,
        bias_m=args.bias,
        drift_mps=args.drift,
        outlier_probability=args.outlier_probability,
        seed=args.seed,
    )
    result = simulate_position_sensor(config)
    measurement_rmse = root_mean_squared_error(
        result.measurements_m, result.ground_truth_m
    )
    save_plot(result, args.output)

    print(f"Samples: {result.time_s.size}")
    print(f"Measurement RMSE: {measurement_rmse:.3f} m")
    print(f"Outliers generated: {np.count_nonzero(result.outliers_m)}")
    print(f"Plot saved to: {args.output}")


if __name__ == "__main__":
    main()

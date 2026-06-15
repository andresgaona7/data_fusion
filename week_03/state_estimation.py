"""Week 3: state, motion models, and dead reckoning in one dimension."""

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
    initial_position_m: float = 0.0
    initial_velocity_mps: float = 0.0
    velocity_noise_std_mps: float = 0.08
    velocity_bias_mps: float = 0.03
    acceleration_noise_std_mps2: float = 0.04
    acceleration_bias_mps2: float = 0.015
    seed: int = 23

    def validate(self) -> None:
        if self.duration_s <= 0:
            raise ValueError("duration_s must be positive")
        if self.sample_rate_hz <= 0:
            raise ValueError("sample_rate_hz must be positive")
        if self.velocity_noise_std_mps < 0:
            raise ValueError("velocity_noise_std_mps cannot be negative")
        if self.acceleration_noise_std_mps2 < 0:
            raise ValueError("acceleration_noise_std_mps2 cannot be negative")


@dataclass(frozen=True)
class SimulationResult:
    time_s: np.ndarray
    true_position_m: np.ndarray
    true_velocity_mps: np.ndarray
    true_acceleration_mps2: np.ndarray
    measured_velocity_mps: np.ndarray
    measured_acceleration_mps2: np.ndarray


@dataclass(frozen=True)
class ExperimentResult:
    simulation: SimulationResult
    position_from_velocity_m: np.ndarray
    position_from_acceleration_m: np.ndarray
    velocity_from_acceleration_mps: np.ndarray
    constant_position_prediction_m: np.ndarray
    constant_velocity_prediction_m: np.ndarray


def acceleration_profile(time_s: np.ndarray) -> np.ndarray:
    """Define a repeatable trajectory with acceleration and coasting periods."""
    time_s = _one_dimensional_nonempty(time_s)
    acceleration_mps2 = np.zeros_like(time_s)
    acceleration_mps2[(time_s >= 0.0) & (time_s < 4.0)] = 0.50
    acceleration_mps2[(time_s >= 9.0) & (time_s < 13.0)] = -0.40
    acceleration_mps2[(time_s >= 13.0) & (time_s < 16.0)] = 0.30
    return acceleration_mps2


def simulate_motion(config: SimulationConfig) -> SimulationResult:
    """Simulate ground truth plus biased velocity and acceleration sensors."""
    config.validate()
    sample_count = int(config.duration_s * config.sample_rate_hz) + 1
    time_s = np.linspace(0.0, config.duration_s, sample_count)
    dt_s = 1.0 / config.sample_rate_hz
    true_acceleration_mps2 = acceleration_profile(time_s)

    true_position_m, true_velocity_mps = integrate_acceleration(
        true_acceleration_mps2,
        dt_s,
        config.initial_position_m,
        config.initial_velocity_mps,
    )

    rng = np.random.default_rng(config.seed)
    measured_velocity_mps = (
        true_velocity_mps
        + config.velocity_bias_mps
        + rng.normal(0.0, config.velocity_noise_std_mps, sample_count)
    )
    measured_acceleration_mps2 = (
        true_acceleration_mps2
        + config.acceleration_bias_mps2
        + rng.normal(0.0, config.acceleration_noise_std_mps2, sample_count)
    )
    return SimulationResult(
        time_s=time_s,
        true_position_m=true_position_m,
        true_velocity_mps=true_velocity_mps,
        true_acceleration_mps2=true_acceleration_mps2,
        measured_velocity_mps=measured_velocity_mps,
        measured_acceleration_mps2=measured_acceleration_mps2,
    )


def integrate_velocity(
    velocity_mps: np.ndarray, dt_s: float, initial_position_m: float = 0.0
) -> np.ndarray:
    """Infer position from velocity using trapezoidal integration."""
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


def integrate_acceleration(
    acceleration_mps2: np.ndarray,
    dt_s: float,
    initial_position_m: float = 0.0,
    initial_velocity_mps: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Infer velocity and position from acceleration using kinematics."""
    acceleration_mps2 = _one_dimensional_nonempty(acceleration_mps2)
    if dt_s <= 0:
        raise ValueError("dt_s must be positive")

    position_m = np.empty_like(acceleration_mps2)
    velocity_mps = np.empty_like(acceleration_mps2)
    position_m[0] = initial_position_m
    velocity_mps[0] = initial_velocity_mps
    for index in range(1, acceleration_mps2.size):
        previous_acceleration = acceleration_mps2[index - 1]
        position_m[index] = (
            position_m[index - 1]
            + velocity_mps[index - 1] * dt_s
            + 0.5 * previous_acceleration * dt_s**2
        )
        velocity_mps[index] = (
            velocity_mps[index - 1] + previous_acceleration * dt_s
        )
    return position_m, velocity_mps


def motion_model_predictions(
    position_m: np.ndarray, velocity_mps: np.ndarray, dt_s: float
) -> tuple[np.ndarray, np.ndarray]:
    """Make one-step position predictions from the previous true state."""
    position_m = _one_dimensional_nonempty(position_m)
    velocity_mps = _one_dimensional_nonempty(velocity_mps)
    if position_m.shape != velocity_mps.shape:
        raise ValueError("position and velocity must have the same shape")
    if dt_s <= 0:
        raise ValueError("dt_s must be positive")

    constant_position_m = position_m.copy()
    constant_velocity_m = position_m.copy()
    constant_position_m[1:] = position_m[:-1]
    constant_velocity_m[1:] = position_m[:-1] + velocity_mps[:-1] * dt_s
    return constant_position_m, constant_velocity_m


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


def run_experiment(config: SimulationConfig) -> ExperimentResult:
    simulation = simulate_motion(config)
    dt_s = 1.0 / config.sample_rate_hz
    position_from_velocity_m = integrate_velocity(
        simulation.measured_velocity_mps,
        dt_s,
        config.initial_position_m,
    )
    (
        position_from_acceleration_m,
        velocity_from_acceleration_mps,
    ) = integrate_acceleration(
        simulation.measured_acceleration_mps2,
        dt_s,
        config.initial_position_m,
        config.initial_velocity_mps,
    )
    (
        constant_position_prediction_m,
        constant_velocity_prediction_m,
    ) = motion_model_predictions(
        simulation.true_position_m,
        simulation.true_velocity_mps,
        dt_s,
    )
    return ExperimentResult(
        simulation=simulation,
        position_from_velocity_m=position_from_velocity_m,
        position_from_acceleration_m=position_from_acceleration_m,
        velocity_from_acceleration_mps=velocity_from_acceleration_mps,
        constant_position_prediction_m=constant_position_prediction_m,
        constant_velocity_prediction_m=constant_velocity_prediction_m,
    )


def save_plot(result: ExperimentResult, output_path: Path) -> None:
    """Plot state estimates, dead-reckoning error, and model predictions."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    simulation = result.simulation
    figure, axes = plt.subplots(
        4, 1, figsize=(11, 12), sharex=True, constrained_layout=True
    )
    position_axis, velocity_axis, error_axis, model_axis = axes

    position_axis.plot(
        simulation.time_s,
        simulation.true_position_m,
        color="black",
        linewidth=2.2,
        label="True position",
    )
    position_axis.plot(
        simulation.time_s,
        result.position_from_velocity_m,
        color="tab:blue",
        label="Position from velocity",
    )
    position_axis.plot(
        simulation.time_s,
        result.position_from_acceleration_m,
        color="tab:red",
        label="Position from acceleration",
    )
    position_axis.set_title("Week 3: State Estimation and Dead Reckoning")
    position_axis.set_ylabel("Position (m)")
    position_axis.grid(alpha=0.25)
    position_axis.legend()

    velocity_axis.plot(
        simulation.time_s,
        simulation.true_velocity_mps,
        color="black",
        linewidth=2,
        label="True velocity",
    )
    velocity_axis.scatter(
        simulation.time_s,
        simulation.measured_velocity_mps,
        s=10,
        alpha=0.35,
        color="tab:blue",
        label="Measured velocity",
    )
    velocity_axis.plot(
        simulation.time_s,
        result.velocity_from_acceleration_mps,
        color="tab:red",
        label="Velocity from acceleration",
    )
    velocity_axis.set_ylabel("Velocity (m/s)")
    velocity_axis.grid(alpha=0.25)
    velocity_axis.legend()

    error_axis.axhline(0.0, color="black", linewidth=1)
    error_axis.plot(
        simulation.time_s,
        result.position_from_velocity_m - simulation.true_position_m,
        color="tab:blue",
        label="Velocity integration error",
    )
    error_axis.plot(
        simulation.time_s,
        result.position_from_acceleration_m - simulation.true_position_m,
        color="tab:red",
        label="Acceleration integration error",
    )
    error_axis.set_ylabel("Position error (m)")
    error_axis.grid(alpha=0.25)
    error_axis.legend()

    model_axis.axhline(0.0, color="black", linewidth=1)
    model_axis.plot(
        simulation.time_s,
        result.constant_position_prediction_m - simulation.true_position_m,
        color="tab:orange",
        label="Constant-position prediction error",
    )
    model_axis.plot(
        simulation.time_s,
        result.constant_velocity_prediction_m - simulation.true_position_m,
        color="tab:green",
        label="Constant-velocity prediction error",
    )
    model_axis.set_xlabel("Time (s)")
    model_axis.set_ylabel("One-step error (m)")
    model_axis.grid(alpha=0.25)
    model_axis.legend()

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
        description="Compare motion models and dead-reckoning estimates."
    )
    parser.add_argument("--velocity-noise-std", type=float, default=0.08)
    parser.add_argument("--velocity-bias", type=float, default=0.03)
    parser.add_argument("--acceleration-noise-std", type=float, default=0.04)
    parser.add_argument("--acceleration-bias", type=float, default=0.015)
    parser.add_argument("--sample-rate", type=float, default=10.0)
    parser.add_argument("--seed", type=int, default=23)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_03/artifacts/state_estimation.png"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config = SimulationConfig(
        sample_rate_hz=args.sample_rate,
        velocity_noise_std_mps=args.velocity_noise_std,
        velocity_bias_mps=args.velocity_bias,
        acceleration_noise_std_mps2=args.acceleration_noise_std,
        acceleration_bias_mps2=args.acceleration_bias,
        seed=args.seed,
    )
    result = run_experiment(config)
    simulation = result.simulation

    metrics = {
        "Position from velocity": root_mean_squared_error(
            result.position_from_velocity_m, simulation.true_position_m
        ),
        "Position from acceleration": root_mean_squared_error(
            result.position_from_acceleration_m, simulation.true_position_m
        ),
        "Constant-position model": root_mean_squared_error(
            result.constant_position_prediction_m[1:],
            simulation.true_position_m[1:],
        ),
        "Constant-velocity model": root_mean_squared_error(
            result.constant_velocity_prediction_m[1:],
            simulation.true_position_m[1:],
        ),
    }
    save_plot(result, args.output)

    for name, rmse in metrics.items():
        print(f"{name} RMSE: {rmse:.3f} m")
    print(
        "Final position errors: "
        f"velocity={result.position_from_velocity_m[-1] - simulation.true_position_m[-1]:.3f} m, "
        f"acceleration={result.position_from_acceleration_m[-1] - simulation.true_position_m[-1]:.3f} m"
    )
    print(f"Plot saved to: {args.output}")


if __name__ == "__main__":
    main()

"""Week 6: matrix Kalman filter for position and velocity."""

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
    duration_s: float = 35.0
    sample_rate_hz: float = 10.0
    velocity_noise_std_mps: float = 0.18
    velocity_bias_mps: float = 0.04
    position_noise_std_m: float = 1.2
    gps_rate_hz: float = 1.0
    gps_dropout_start_s: float | None = None
    gps_dropout_end_s: float | None = None
    gps_outlier_time_s: float | None = None
    gps_outlier_m: float = 8.0
    seed: int = 63

    def validate(self) -> None:
        if self.duration_s <= 0:
            raise ValueError("duration_s must be positive")
        if self.sample_rate_hz <= 0:
            raise ValueError("sample_rate_hz must be positive")
        if self.gps_rate_hz <= 0:
            raise ValueError("gps_rate_hz must be positive")
        if self.gps_rate_hz > self.sample_rate_hz:
            raise ValueError("gps_rate_hz cannot exceed sample_rate_hz")
        if self.velocity_noise_std_mps < 0:
            raise ValueError("velocity_noise_std_mps cannot be negative")
        if self.position_noise_std_m < 0:
            raise ValueError("position_noise_std_m cannot be negative")


@dataclass(frozen=True)
class KalmanConfig:
    acceleration_process_std_mps2: float = 0.45
    position_measurement_variance: float = 1.2**2
    velocity_measurement_variance: float = 0.18**2
    initial_position_m: float = 0.0
    initial_velocity_mps: float = 0.0
    initial_position_variance: float = 9.0
    initial_velocity_variance: float = 1.0

    def validate(self) -> None:
        if self.acceleration_process_std_mps2 < 0:
            raise ValueError("acceleration_process_std_mps2 cannot be negative")
        if self.position_measurement_variance < 0:
            raise ValueError("position_measurement_variance cannot be negative")
        if self.velocity_measurement_variance < 0:
            raise ValueError("velocity_measurement_variance cannot be negative")
        if self.initial_position_variance < 0:
            raise ValueError("initial_position_variance cannot be negative")
        if self.initial_velocity_variance < 0:
            raise ValueError("initial_velocity_variance cannot be negative")


@dataclass(frozen=True)
class SimulationResult:
    time_s: np.ndarray
    true_position_m: np.ndarray
    true_velocity_mps: np.ndarray
    measured_velocity_mps: np.ndarray
    gps_position_m: np.ndarray
    gps_available: np.ndarray
    gps_outlier_mask: np.ndarray


@dataclass(frozen=True)
class KalmanResult:
    prior_state: np.ndarray
    posterior_state: np.ndarray
    prior_covariance: np.ndarray
    posterior_covariance: np.ndarray
    velocity_innovation_mps: np.ndarray
    position_innovation_m: np.ndarray
    velocity_gain: np.ndarray
    position_gain: np.ndarray


@dataclass(frozen=True)
class ExperimentResult:
    simulation: SimulationResult
    kalman: KalmanResult
    dead_reckoning_position_m: np.ndarray
    config: KalmanConfig


def velocity_profile(time_s: np.ndarray) -> np.ndarray:
    time_s = _one_dimensional_nonempty(time_s)
    return (
        0.9
        + 0.55 * np.sin(0.35 * time_s)
        + 0.20 * np.sin(1.25 * time_s)
    )


def integrate_velocity(
    velocity_mps: np.ndarray, dt_s: float, initial_position_m: float = 0.0
) -> np.ndarray:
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
    config.validate()
    sample_count = int(config.duration_s * config.sample_rate_hz) + 1
    time_s = np.linspace(0.0, config.duration_s, sample_count)
    dt_s = 1.0 / config.sample_rate_hz
    true_velocity_mps = velocity_profile(time_s)
    true_position_m = integrate_velocity(true_velocity_mps, dt_s)

    rng = np.random.default_rng(config.seed)
    measured_velocity_mps = (
        true_velocity_mps
        + config.velocity_bias_mps
        + rng.normal(0.0, config.velocity_noise_std_mps, sample_count)
    )

    gps_step = max(1, int(round(config.sample_rate_hz / config.gps_rate_hz)))
    gps_available = np.zeros(sample_count, dtype=bool)
    gps_available[::gps_step] = True
    if config.gps_dropout_start_s is not None and config.gps_dropout_end_s is not None:
        dropout = (
            (time_s >= config.gps_dropout_start_s)
            & (time_s <= config.gps_dropout_end_s)
        )
        gps_available[dropout] = False

    gps_position_m = np.full(sample_count, np.nan)
    gps_position_m[gps_available] = (
        true_position_m[gps_available]
        + rng.normal(0.0, config.position_noise_std_m, np.count_nonzero(gps_available))
    )
    gps_outlier_mask = np.zeros(sample_count, dtype=bool)
    if config.gps_outlier_time_s is not None:
        outlier_index = int(np.argmin(np.abs(time_s - config.gps_outlier_time_s)))
        gps_available[outlier_index] = True
        gps_position_m[outlier_index] = (
            true_position_m[outlier_index] + config.gps_outlier_m
        )
        gps_outlier_mask[outlier_index] = True

    return SimulationResult(
        time_s=time_s,
        true_position_m=true_position_m,
        true_velocity_mps=true_velocity_mps,
        measured_velocity_mps=measured_velocity_mps,
        gps_position_m=gps_position_m,
        gps_available=gps_available,
        gps_outlier_mask=gps_outlier_mask,
    )


def process_matrices(dt_s: float, acceleration_process_std_mps2: float) -> tuple[np.ndarray, np.ndarray]:
    if dt_s <= 0:
        raise ValueError("dt_s must be positive")
    if acceleration_process_std_mps2 < 0:
        raise ValueError("acceleration_process_std_mps2 cannot be negative")
    transition = np.array([[1.0, dt_s], [0.0, 1.0]])
    acceleration_input = np.array([[0.5 * dt_s**2], [dt_s]])
    process_noise = (
        acceleration_process_std_mps2**2
        * acceleration_input
        @ acceleration_input.T
    )
    return transition, process_noise


def predict(
    state: np.ndarray,
    covariance: np.ndarray,
    transition: np.ndarray,
    process_noise: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    state = _state_vector(state)
    covariance = _covariance_matrix(covariance)
    prior_state = transition @ state
    prior_covariance = transition @ covariance @ transition.T + process_noise
    prior_covariance = 0.5 * (prior_covariance + prior_covariance.T)
    return prior_state, prior_covariance


def update(
    state: np.ndarray,
    covariance: np.ndarray,
    measurement: float,
    observation: np.ndarray,
    measurement_variance: float,
) -> tuple[np.ndarray, np.ndarray, float, np.ndarray]:
    state = _state_vector(state)
    covariance = _covariance_matrix(covariance)
    observation = np.asarray(observation, dtype=float)
    if observation.shape != (1, 2):
        raise ValueError("observation must have shape (1, 2)")
    if measurement_variance < 0:
        raise ValueError("measurement_variance cannot be negative")

    innovation = float(measurement - (observation @ state)[0])
    innovation_covariance = float((observation @ covariance @ observation.T)[0, 0] + measurement_variance)
    if innovation_covariance <= 0:
        raise ValueError("innovation covariance must be positive")
    kalman_gain = (covariance @ observation.T / innovation_covariance).reshape(2)
    posterior_state = state + kalman_gain * innovation
    identity = np.eye(2)
    gain_column = kalman_gain.reshape(2, 1)
    posterior_covariance = (identity - gain_column @ observation) @ covariance
    posterior_covariance = 0.5 * (posterior_covariance + posterior_covariance.T)
    return posterior_state, posterior_covariance, innovation, kalman_gain


def run_matrix_kalman(
    simulation: SimulationResult,
    config: KalmanConfig,
) -> KalmanResult:
    config.validate()
    dt_s = simulation.time_s[1] - simulation.time_s[0]
    transition, process_noise = process_matrices(
        dt_s, config.acceleration_process_std_mps2
    )
    position_observation = np.array([[1.0, 0.0]])
    velocity_observation = np.array([[0.0, 1.0]])

    sample_count = simulation.time_s.size
    prior_state = np.empty((sample_count, 2))
    posterior_state = np.empty((sample_count, 2))
    prior_covariance = np.empty((sample_count, 2, 2))
    posterior_covariance = np.empty((sample_count, 2, 2))
    velocity_innovation_mps = np.full(sample_count, np.nan)
    position_innovation_m = np.full(sample_count, np.nan)
    velocity_gain = np.full((sample_count, 2), np.nan)
    position_gain = np.full((sample_count, 2), np.nan)

    state = np.array([config.initial_position_m, config.initial_velocity_mps], dtype=float)
    covariance = np.diag(
        [config.initial_position_variance, config.initial_velocity_variance]
    )
    for index in range(sample_count):
        state, covariance = predict(state, covariance, transition, process_noise)
        prior_state[index] = state
        prior_covariance[index] = covariance

        state, covariance, innovation, gain = update(
            state,
            covariance,
            simulation.measured_velocity_mps[index],
            velocity_observation,
            config.velocity_measurement_variance,
        )
        velocity_innovation_mps[index] = innovation
        velocity_gain[index] = gain

        if simulation.gps_available[index]:
            state, covariance, innovation, gain = update(
                state,
                covariance,
                float(simulation.gps_position_m[index]),
                position_observation,
                config.position_measurement_variance,
            )
            position_innovation_m[index] = innovation
            position_gain[index] = gain

        posterior_state[index] = state
        posterior_covariance[index] = covariance

    return KalmanResult(
        prior_state=prior_state,
        posterior_state=posterior_state,
        prior_covariance=prior_covariance,
        posterior_covariance=posterior_covariance,
        velocity_innovation_mps=velocity_innovation_mps,
        position_innovation_m=position_innovation_m,
        velocity_gain=velocity_gain,
        position_gain=position_gain,
    )


def run_experiment(
    simulation_config: SimulationConfig,
    kalman_config: KalmanConfig,
) -> ExperimentResult:
    simulation = simulate_sensors(simulation_config)
    kalman = run_matrix_kalman(simulation, kalman_config)
    dt_s = simulation.time_s[1] - simulation.time_s[0]
    dead_reckoning_position_m = integrate_velocity(
        simulation.measured_velocity_mps, dt_s
    )
    return ExperimentResult(
        simulation=simulation,
        kalman=kalman,
        dead_reckoning_position_m=dead_reckoning_position_m,
        config=kalman_config,
    )


def root_mean_squared_error(estimate: np.ndarray, reference: np.ndarray) -> float:
    estimate = np.asarray(estimate, dtype=float)
    reference = np.asarray(reference, dtype=float)
    if estimate.shape != reference.shape:
        raise ValueError("estimate and reference must have the same shape")
    if estimate.size == 0:
        raise ValueError("cannot calculate RMSE for empty arrays")
    return float(np.sqrt(np.mean((estimate - reference) ** 2)))


def save_plot(result: ExperimentResult, output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    simulation = result.simulation
    kalman = result.kalman
    position_std = np.sqrt(kalman.posterior_covariance[:, 0, 0])
    velocity_std = np.sqrt(kalman.posterior_covariance[:, 1, 1])

    figure, axes = plt.subplots(
        4, 1, figsize=(11, 12), sharex=True, constrained_layout=True
    )
    position_axis, velocity_axis, error_axis, innovation_axis = axes

    position_axis.plot(simulation.time_s, simulation.true_position_m, color="black", linewidth=2.2, label="True position")
    position_axis.plot(simulation.time_s, result.dead_reckoning_position_m, color="tab:orange", alpha=0.8, label="Velocity dead reckoning")
    position_axis.plot(simulation.time_s, kalman.posterior_state[:, 0], color="tab:blue", label="Matrix KF position")
    position_axis.fill_between(simulation.time_s, kalman.posterior_state[:, 0] - 2 * position_std, kalman.posterior_state[:, 0] + 2 * position_std, color="tab:blue", alpha=0.12, label="Position +/- 2 std")
    position_axis.scatter(simulation.time_s[simulation.gps_available], simulation.gps_position_m[simulation.gps_available], color="tab:green", s=22, alpha=0.55, label="GPS position")
    if np.any(simulation.gps_outlier_mask):
        position_axis.scatter(simulation.time_s[simulation.gps_outlier_mask], simulation.gps_position_m[simulation.gps_outlier_mask], color="tab:red", s=55, marker="x", label="GPS outlier")
    position_axis.set_title("Week 6: Matrix Kalman Filter")
    position_axis.set_ylabel("Position (m)")
    position_axis.grid(alpha=0.25)
    position_axis.legend(ncol=2)

    velocity_axis.plot(simulation.time_s, simulation.true_velocity_mps, color="black", linewidth=2, label="True velocity")
    velocity_axis.scatter(simulation.time_s, simulation.measured_velocity_mps, color="tab:orange", s=10, alpha=0.3, label="Velocity measurement")
    velocity_axis.plot(simulation.time_s, kalman.posterior_state[:, 1], color="tab:purple", label="Matrix KF velocity")
    velocity_axis.fill_between(simulation.time_s, kalman.posterior_state[:, 1] - 2 * velocity_std, kalman.posterior_state[:, 1] + 2 * velocity_std, color="tab:purple", alpha=0.12, label="Velocity +/- 2 std")
    velocity_axis.set_ylabel("Velocity (m/s)")
    velocity_axis.grid(alpha=0.25)
    velocity_axis.legend(ncol=2)

    error_axis.axhline(0.0, color="black", linewidth=1)
    error_axis.plot(simulation.time_s, result.dead_reckoning_position_m - simulation.true_position_m, color="tab:orange", label="Dead-reckoning error")
    error_axis.plot(simulation.time_s, kalman.posterior_state[:, 0] - simulation.true_position_m, color="tab:blue", label="Matrix KF position error")
    error_axis.set_ylabel("Position error (m)")
    error_axis.grid(alpha=0.25)
    error_axis.legend()

    innovation_axis.axhline(0.0, color="black", linewidth=1)
    innovation_axis.plot(simulation.time_s, kalman.velocity_innovation_mps, color="tab:purple", alpha=0.85, label="Velocity innovation")
    innovation_axis.scatter(simulation.time_s[simulation.gps_available], kalman.position_innovation_m[simulation.gps_available], color="tab:green", s=18, label="GPS position innovation")
    innovation_axis.set_xlabel("Time (s)")
    innovation_axis.set_ylabel("Innovation")
    innovation_axis.grid(alpha=0.25)
    innovation_axis.legend()

    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def _state_vector(state: np.ndarray) -> np.ndarray:
    state = np.asarray(state, dtype=float)
    if state.shape != (2,):
        raise ValueError("state must have shape (2,)")
    return state


def _covariance_matrix(covariance: np.ndarray) -> np.ndarray:
    covariance = np.asarray(covariance, dtype=float)
    if covariance.shape != (2, 2):
        raise ValueError("covariance must have shape (2, 2)")
    return covariance


def _one_dimensional_nonempty(values: np.ndarray) -> np.ndarray:
    values = np.asarray(values, dtype=float)
    if values.ndim != 1:
        raise ValueError("values must be a one-dimensional array")
    if values.size == 0:
        raise ValueError("values cannot be empty")
    return values


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Fuse velocity and GPS-like position with a matrix Kalman filter."
    )
    parser.add_argument("--process-std", type=float, default=0.45)
    parser.add_argument("--position-variance", type=float, default=1.2**2)
    parser.add_argument("--velocity-variance", type=float, default=0.18**2)
    parser.add_argument("--gps-dropout-start", type=float, default=None)
    parser.add_argument("--gps-dropout-end", type=float, default=None)
    parser.add_argument("--gps-outlier-time", type=float, default=None)
    parser.add_argument("--gps-outlier", type=float, default=8.0)
    parser.add_argument("--velocity-bias", type=float, default=0.04)
    parser.add_argument("--seed", type=int, default=63)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_06/artifacts/matrix_kalman.png"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    simulation_config = SimulationConfig(
        velocity_bias_mps=args.velocity_bias,
        gps_dropout_start_s=args.gps_dropout_start,
        gps_dropout_end_s=args.gps_dropout_end,
        gps_outlier_time_s=args.gps_outlier_time,
        gps_outlier_m=args.gps_outlier,
        seed=args.seed,
    )
    kalman_config = KalmanConfig(
        acceleration_process_std_mps2=args.process_std,
        position_measurement_variance=args.position_variance,
        velocity_measurement_variance=args.velocity_variance,
    )
    result = run_experiment(simulation_config, kalman_config)
    simulation = result.simulation
    kalman = result.kalman
    dead_reckoning_rmse = root_mean_squared_error(
        result.dead_reckoning_position_m, simulation.true_position_m
    )
    kalman_position_rmse = root_mean_squared_error(
        kalman.posterior_state[:, 0], simulation.true_position_m
    )
    kalman_velocity_rmse = root_mean_squared_error(
        kalman.posterior_state[:, 1], simulation.true_velocity_mps
    )
    save_plot(result, args.output)

    print(f"Process acceleration std: {kalman_config.acceleration_process_std_mps2:.3f} m/s^2")
    print(f"Position measurement variance: {kalman_config.position_measurement_variance:.4f}")
    print(f"Velocity measurement variance: {kalman_config.velocity_measurement_variance:.4f}")
    print(f"GPS updates used: {int(np.count_nonzero(simulation.gps_available))}")
    print(f"GPS outliers inserted: {int(np.count_nonzero(simulation.gps_outlier_mask))}")
    print(f"Dead-reckoning position RMSE: {dead_reckoning_rmse:.3f} m")
    print(f"Matrix KF position RMSE: {kalman_position_rmse:.3f} m")
    print(f"Matrix KF velocity RMSE: {kalman_velocity_rmse:.3f} m/s")
    print(f"Final position error: {kalman.posterior_state[-1, 0] - simulation.true_position_m[-1]:.3f} m")
    print(f"Final velocity error: {kalman.posterior_state[-1, 1] - simulation.true_velocity_mps[-1]:.3f} m/s")
    print(f"Plot saved to: {args.output}")


if __name__ == "__main__":
    main()

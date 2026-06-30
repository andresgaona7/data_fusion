"""Week 10: multi-sensor Extended Kalman Filter localization."""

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

from week_07.robot_motion import (
    Pose2D,
    RobotConfig,
    TrajectoryResult,
    WheelCommand,
    body_twist_from_wheels,
    simulate_trajectory,
    wrap_angle,
)
from week_08.sensor_simulation import (
    Measurement,
    SensorConfig,
    circle_commands,
    dead_reckon_from_encoders,
    default_commands,
    generate_measurements,
    interpolate_truth,
    measurement_counts,
    straight_commands,
)

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


@dataclass(frozen=True)
class MultiSensorEkfConfig:
    process_std_forward_mps: float = 0.035
    process_std_yaw_rate_radps: float = 0.025
    initial_position_std_m: float = 0.45
    initial_heading_std_rad: float = 0.25
    initial_error: tuple[float, float, float] = (0.25, -0.20, 0.35)

    def validate(self) -> None:
        for name, value in (
            ("process_std_forward_mps", self.process_std_forward_mps),
            ("process_std_yaw_rate_radps", self.process_std_yaw_rate_radps),
            ("initial_position_std_m", self.initial_position_std_m),
            ("initial_heading_std_rad", self.initial_heading_std_rad),
        ):
            if value <= 0:
                raise ValueError(f"{name} must be positive")


@dataclass(frozen=True)
class MultiSensorEkfResult:
    truth: TrajectoryResult
    measurements: list[Measurement]
    estimate_time_s: np.ndarray
    estimates: np.ndarray
    covariances: np.ndarray
    dead_reckoning_time_s: np.ndarray
    dead_reckoning_poses: np.ndarray
    position_rmse_m: float
    dead_reckoning_position_rmse_m: float
    max_position_error_m: float
    final_position_error_m: float
    final_heading_error_rad: float
    measurement_counts: dict[str, int]


def motion_model(
    state: np.ndarray,
    forward_mps: float,
    yaw_rate_radps: float,
    dt_s: float,
) -> np.ndarray:
    if dt_s < 0:
        raise ValueError("dt_s cannot be negative")
    x_m, y_m, heading_rad = np.asarray(state, dtype=float)
    return np.array(
        [
            x_m + forward_mps * dt_s * np.cos(heading_rad),
            y_m + forward_mps * dt_s * np.sin(heading_rad),
            wrap_angle(heading_rad + yaw_rate_radps * dt_s),
        ]
    )


def motion_jacobian(state: np.ndarray, forward_mps: float, dt_s: float) -> np.ndarray:
    heading_rad = float(state[2])
    distance_m = forward_mps * dt_s
    return np.array(
        [
            [1.0, 0.0, -distance_m * np.sin(heading_rad)],
            [0.0, 1.0, distance_m * np.cos(heading_rad)],
            [0.0, 0.0, 1.0],
        ]
    )


def predict(
    state: np.ndarray,
    covariance: np.ndarray,
    forward_mps: float,
    yaw_rate_radps: float,
    dt_s: float,
    config: MultiSensorEkfConfig,
) -> tuple[np.ndarray, np.ndarray]:
    predicted_state = motion_model(state, forward_mps, yaw_rate_radps, dt_s)
    F = motion_jacobian(state, forward_mps, dt_s)
    process_covariance = np.diag(
        [
            (config.process_std_forward_mps * dt_s) ** 2,
            (config.process_std_forward_mps * dt_s) ** 2,
            (config.process_std_yaw_rate_radps * dt_s) ** 2,
        ]
    )
    predicted_covariance = F @ covariance @ F.T + process_covariance
    return predicted_state, 0.5 * (predicted_covariance + predicted_covariance.T)


def update_gps(
    state: np.ndarray,
    covariance: np.ndarray,
    measurement_xy_m: np.ndarray,
    measurement_covariance: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    H = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    innovation = np.asarray(measurement_xy_m, dtype=float) - state[:2]
    return _linear_update(state, covariance, innovation, H, measurement_covariance)


def update_compass(
    state: np.ndarray,
    covariance: np.ndarray,
    measurement_heading_rad: float,
    measurement_covariance: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    H = np.array([[0.0, 0.0, 1.0]])
    innovation = np.array([wrap_angle(measurement_heading_rad - state[2])])
    return _linear_update(state, covariance, innovation, H, measurement_covariance)


def _linear_update(
    state: np.ndarray,
    covariance: np.ndarray,
    innovation: np.ndarray,
    observation_jacobian: np.ndarray,
    measurement_covariance: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    H = observation_jacobian
    S = H @ covariance @ H.T + measurement_covariance
    K = covariance @ H.T @ np.linalg.inv(S)
    updated_state = state + K @ innovation
    updated_state[2] = wrap_angle(updated_state[2])
    identity = np.eye(covariance.shape[0])
    updated_covariance = (identity - K @ H) @ covariance
    return updated_state, 0.5 * (updated_covariance + updated_covariance.T)


def run_multi_sensor_ekf(
    commands: list[WheelCommand] | None = None,
    robot_config: RobotConfig | None = None,
    sensor_config: SensorConfig | None = None,
    ekf_config: MultiSensorEkfConfig | None = None,
) -> MultiSensorEkfResult:
    commands = commands if commands is not None else default_commands()
    robot_config = robot_config if robot_config is not None else RobotConfig(dt_s=0.02)
    sensor_config = sensor_config if sensor_config is not None else default_sensor_config()
    ekf_config = ekf_config if ekf_config is not None else MultiSensorEkfConfig()
    robot_config.validate()
    sensor_config.validate()
    ekf_config.validate()

    truth = simulate_trajectory(commands, robot_config)
    measurements = generate_measurements(truth, commands, robot_config, sensor_config)
    initial_state = truth.poses[0].copy() + np.asarray(ekf_config.initial_error, dtype=float)
    initial_state[2] = wrap_angle(initial_state[2])
    dr_time_s, dr_poses = dead_reckon_from_encoders(
        measurements, robot_config.wheel_base_m, Pose2D(*initial_state)
    )

    state = initial_state.copy()
    covariance = np.diag(
        [
            ekf_config.initial_position_std_m**2,
            ekf_config.initial_position_std_m**2,
            ekf_config.initial_heading_std_rad**2,
        ]
    )
    latest_forward_mps = 0.0
    latest_yaw_rate_radps = 0.0
    previous_time_s = 0.0
    estimate_times = [previous_time_s]
    estimates = [state.copy()]
    covariances = [covariance.copy()]

    for measurement in measurements:
        current_time_s = max(float(measurement.timestamp_s), previous_time_s)
        dt_s = current_time_s - previous_time_s
        if dt_s > 0:
            state, covariance = predict(
                state,
                covariance,
                latest_forward_mps,
                latest_yaw_rate_radps,
                dt_s,
                ekf_config,
            )
            previous_time_s = current_time_s

        if measurement.sensor_type == "encoder":
            left_mps = float(measurement.value[0])
            right_mps = float(measurement.value[1])
            latest_forward_mps, encoder_yaw_rate = body_twist_from_wheels(
                left_mps, right_mps, robot_config.wheel_base_m
            )
            if latest_yaw_rate_radps == 0.0:
                latest_yaw_rate_radps = encoder_yaw_rate
        elif measurement.sensor_type == "gyro":
            latest_yaw_rate_radps = float(measurement.value[0])
        elif measurement.sensor_type == "compass":
            state, covariance = update_compass(
                state, covariance, float(measurement.value[0]), measurement.covariance
            )
        elif measurement.sensor_type == "gps":
            state, covariance = update_gps(
                state, covariance, measurement.value, measurement.covariance
            )
        else:
            raise ValueError(f"unknown sensor type: {measurement.sensor_type}")

        estimate_times.append(previous_time_s)
        estimates.append(state.copy())
        covariances.append(covariance.copy())

    estimate_time_s = np.asarray(estimate_times)
    estimates_array = np.asarray(estimates)
    covariances_array = np.asarray(covariances)
    truth_at_estimates = interpolate_truth(
        truth, np.clip(estimate_time_s, truth.time_s[0], truth.time_s[-1])
    )
    truth_at_dr = interpolate_truth(truth, dr_time_s)
    position_error_m = np.linalg.norm(
        estimates_array[:, :2] - truth_at_estimates[:, :2], axis=1
    )
    dr_position_error_m = np.linalg.norm(dr_poses[:, :2] - truth_at_dr[:, :2], axis=1)
    heading_error_rad = wrap_angle(estimates_array[:, 2] - truth_at_estimates[:, 2])

    return MultiSensorEkfResult(
        truth=truth,
        measurements=measurements,
        estimate_time_s=estimate_time_s,
        estimates=estimates_array,
        covariances=covariances_array,
        dead_reckoning_time_s=dr_time_s,
        dead_reckoning_poses=dr_poses,
        position_rmse_m=float(np.sqrt(np.mean(position_error_m**2))),
        dead_reckoning_position_rmse_m=float(np.sqrt(np.mean(dr_position_error_m**2))),
        max_position_error_m=float(np.max(position_error_m)),
        final_position_error_m=float(position_error_m[-1]),
        final_heading_error_rad=float(heading_error_rad[-1]),
        measurement_counts=measurement_counts(measurements),
    )


def default_sensor_config() -> SensorConfig:
    return SensorConfig(
        encoder_bias_mps=0.0,
        gyro_bias_radps=0.0,
        compass_bias_rad=0.0,
        gps_bias_m=(0.0, 0.0),
    )


def scenario_commands(name: str) -> list[WheelCommand]:
    if name == "mixed":
        return default_commands()
    if name == "straight":
        return straight_commands()
    if name == "circle":
        return circle_commands()
    raise ValueError(f"unknown scenario: {name}")


def save_plot(result: MultiSensorEkfResult, output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(3, 1, figsize=(10, 12), constrained_layout=True)
    trajectory_axis, error_axis, covariance_axis = axes

    gps_measurements = [
        measurement for measurement in result.measurements if measurement.sensor_type == "gps"
    ]
    trajectory_axis.plot(
        result.truth.poses[:, 0],
        result.truth.poses[:, 1],
        color="tab:blue",
        label="Ground truth",
    )
    trajectory_axis.plot(
        result.dead_reckoning_poses[:, 0],
        result.dead_reckoning_poses[:, 1],
        color="tab:gray",
        label="Encoder dead reckoning",
    )
    trajectory_axis.plot(
        result.estimates[:, 0],
        result.estimates[:, 1],
        color="tab:orange",
        label="Multi-sensor EKF",
    )
    if gps_measurements:
        gps_values = np.asarray([measurement.value for measurement in gps_measurements])
        trajectory_axis.scatter(
            gps_values[:, 0],
            gps_values[:, 1],
            color="tab:green",
            s=20,
            alpha=0.7,
            label="GPS",
        )
    trajectory_axis.set_title("Week 10: Multi-Sensor EKF")
    trajectory_axis.set_xlabel("Global x (m)")
    trajectory_axis.set_ylabel("Global y (m)")
    trajectory_axis.axis("equal")
    trajectory_axis.grid(alpha=0.25)
    trajectory_axis.legend()

    truth_at_estimates = interpolate_truth(
        result.truth,
        np.clip(result.estimate_time_s, result.truth.time_s[0], result.truth.time_s[-1]),
    )
    position_error_m = np.linalg.norm(
        result.estimates[:, :2] - truth_at_estimates[:, :2], axis=1
    )
    heading_error_rad = np.abs(wrap_angle(result.estimates[:, 2] - truth_at_estimates[:, 2]))
    error_axis.plot(result.estimate_time_s, position_error_m, label="EKF position error")
    error_axis.plot(result.estimate_time_s, heading_error_rad, label="EKF heading error")
    error_axis.set_title("Estimator error")
    error_axis.set_xlabel("Time (s)")
    error_axis.set_ylabel("Error (m or rad)")
    error_axis.grid(alpha=0.25)
    error_axis.legend()

    covariance_axis.plot(
        result.estimate_time_s, np.sqrt(result.covariances[:, 0, 0]), label="x std (m)"
    )
    covariance_axis.plot(
        result.estimate_time_s, np.sqrt(result.covariances[:, 1, 1]), label="y std (m)"
    )
    covariance_axis.plot(
        result.estimate_time_s,
        np.sqrt(result.covariances[:, 2, 2]),
        label="heading std (rad)",
    )
    covariance_axis.set_title("EKF uncertainty")
    covariance_axis.set_xlabel("Time (s)")
    covariance_axis.set_ylabel("Standard deviation")
    covariance_axis.grid(alpha=0.25)
    covariance_axis.legend()

    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    default_sensors = default_sensor_config()
    parser.add_argument(
        "--scenario", choices=["mixed", "straight", "circle"], default="mixed"
    )
    parser.add_argument("--seed", type=int, default=default_sensors.seed)
    parser.add_argument("--gps-std", type=float, default=default_sensors.gps_noise_std_m)
    parser.add_argument(
        "--compass-std", type=float, default=default_sensors.compass_noise_std_rad
    )
    parser.add_argument("--gyro-bias", type=float, default=default_sensors.gyro_bias_radps)
    parser.add_argument(
        "--encoder-bias", type=float, default=default_sensors.encoder_bias_mps
    )
    parser.add_argument("--compass-bias", type=float, default=default_sensors.compass_bias_rad)
    parser.add_argument("--gps-bias-x", type=float, default=default_sensors.gps_bias_m[0])
    parser.add_argument("--gps-bias-y", type=float, default=default_sensors.gps_bias_m[1])
    parser.add_argument("--initial-x-error", type=float, default=0.25)
    parser.add_argument("--initial-y-error", type=float, default=-0.20)
    parser.add_argument("--initial-heading-error", type=float, default=0.35)
    parser.add_argument(
        "--initial-position-std",
        type=float,
        default=MultiSensorEkfConfig.initial_position_std_m,
    )
    parser.add_argument(
        "--initial-heading-std",
        type=float,
        default=MultiSensorEkfConfig.initial_heading_std_rad,
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_10/artifacts/multi_sensor_ekf.png"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    result = run_multi_sensor_ekf(
        commands=scenario_commands(args.scenario),
        sensor_config=SensorConfig(
            gps_noise_std_m=args.gps_std,
            compass_noise_std_rad=args.compass_std,
            gyro_bias_radps=args.gyro_bias,
            encoder_bias_mps=args.encoder_bias,
            compass_bias_rad=args.compass_bias,
            gps_bias_m=(args.gps_bias_x, args.gps_bias_y),
            seed=args.seed,
        ),
        ekf_config=MultiSensorEkfConfig(
            initial_position_std_m=args.initial_position_std,
            initial_heading_std_rad=args.initial_heading_std,
            initial_error=(
                args.initial_x_error,
                args.initial_y_error,
                args.initial_heading_error,
            ),
        ),
    )
    save_plot(result, args.output)
    print(f"Scenario: {args.scenario}")
    print(f"Measurements: {len(result.measurements)}")
    for sensor_type in ("encoder", "gyro", "compass", "gps"):
        print(f"{sensor_type.title()} measurements: {result.measurement_counts.get(sensor_type, 0)}")
    print(f"EKF position RMSE: {result.position_rmse_m:.3f} m")
    print(
        "Dead-reckoning position RMSE: "
        f"{result.dead_reckoning_position_rmse_m:.3f} m"
    )
    print(f"Maximum EKF position error: {result.max_position_error_m:.3f} m")
    print(f"Final EKF position error: {result.final_position_error_m:.3f} m")
    print(f"Final EKF heading error: {result.final_heading_error_rad:.3f} rad")
    print(f"Saved plot: {args.output}")


if __name__ == "__main__":
    main()

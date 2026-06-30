"""Week 8: asynchronous 2D robot sensor simulation."""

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
    step_differential_drive,
    wrap_angle,
)

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


@dataclass(frozen=True)
class SensorConfig:
    encoder_rate_hz: float = 20.0
    gyro_rate_hz: float = 20.0
    compass_rate_hz: float = 2.0
    gps_rate_hz: float = 1.0
    encoder_noise_std_mps: float = 0.025
    encoder_bias_mps: float = 0.015
    gyro_noise_std_radps: float = 0.018
    gyro_bias_radps: float = 0.006
    compass_noise_std_rad: float = 0.06
    compass_bias_rad: float = 0.03
    gps_noise_std_m: float = 0.45
    gps_bias_m: tuple[float, float] = (0.18, -0.12)
    timestamp_jitter_std_s: float = 0.0
    latency_s: float = 0.0
    seed: int = 88

    def validate(self) -> None:
        for name, value in (
            ("encoder_rate_hz", self.encoder_rate_hz),
            ("gyro_rate_hz", self.gyro_rate_hz),
            ("compass_rate_hz", self.compass_rate_hz),
            ("gps_rate_hz", self.gps_rate_hz),
        ):
            if value <= 0:
                raise ValueError(f"{name} must be positive")
        for name, value in (
            ("encoder_noise_std_mps", self.encoder_noise_std_mps),
            ("gyro_noise_std_radps", self.gyro_noise_std_radps),
            ("compass_noise_std_rad", self.compass_noise_std_rad),
            ("gps_noise_std_m", self.gps_noise_std_m),
            ("timestamp_jitter_std_s", self.timestamp_jitter_std_s),
        ):
            if value < 0:
                raise ValueError(f"{name} cannot be negative")


@dataclass(frozen=True)
class Measurement:
    timestamp_s: float
    true_time_s: float
    sensor_type: str
    value: np.ndarray
    covariance: np.ndarray


@dataclass(frozen=True)
class SensorSimulationResult:
    truth: TrajectoryResult
    measurements: list[Measurement]
    dead_reckoning_time_s: np.ndarray
    dead_reckoning_poses: np.ndarray
    position_rmse_m: float
    max_position_error_m: float


def default_commands() -> list[WheelCommand]:
    return [
        WheelCommand(0.60, 0.60, 4.0),
        WheelCommand(0.35, 0.78, 5.0),
        WheelCommand(0.65, 0.25, 4.0),
        WheelCommand(-0.45, 0.45, 2.5),
        WheelCommand(0.55, 0.55, 3.5),
    ]


def straight_commands() -> list[WheelCommand]:
    return [WheelCommand(0.65, 0.65, 10.0)]


def circle_commands() -> list[WheelCommand]:
    return [WheelCommand(0.35, 0.75, 12.0)]


def command_at_time(commands: list[WheelCommand], time_s: float) -> WheelCommand:
    if time_s < 0:
        raise ValueError("time_s cannot be negative")
    elapsed = 0.0
    for index, command in enumerate(commands):
        elapsed += command.duration_s
        if index == len(commands) - 1 or time_s < elapsed - 1e-12:
            return command
    return commands[-1]


def generate_measurements(
    truth: TrajectoryResult,
    commands: list[WheelCommand],
    robot_config: RobotConfig,
    sensor_config: SensorConfig,
) -> list[Measurement]:
    sensor_config.validate()
    rng = np.random.default_rng(sensor_config.seed)
    duration_s = float(truth.time_s[-1])
    measurements: list[Measurement] = []

    measurements.extend(
        _sample_encoder_measurements(truth, commands, sensor_config, rng, duration_s)
    )
    measurements.extend(
        _sample_gyro_measurements(
            truth, commands, robot_config, sensor_config, rng, duration_s
        )
    )
    measurements.extend(
        _sample_compass_measurements(truth, sensor_config, rng, duration_s)
    )
    measurements.extend(_sample_gps_measurements(truth, sensor_config, rng, duration_s))
    measurements.sort(key=lambda measurement: (measurement.timestamp_s, measurement.sensor_type))
    return measurements


def run_sensor_simulation(
    commands: list[WheelCommand] | None = None,
    robot_config: RobotConfig | None = None,
    sensor_config: SensorConfig | None = None,
) -> SensorSimulationResult:
    commands = commands if commands is not None else default_commands()
    robot_config = robot_config if robot_config is not None else RobotConfig(dt_s=0.02)
    sensor_config = sensor_config if sensor_config is not None else SensorConfig()
    truth = simulate_trajectory(commands, robot_config)
    measurements = generate_measurements(truth, commands, robot_config, sensor_config)
    dr_time_s, dr_poses = dead_reckon_from_encoders(
        measurements, robot_config.wheel_base_m, Pose2D(*truth.poses[0])
    )
    truth_at_dr = interpolate_truth(truth, dr_time_s)
    position_error_m = np.linalg.norm(dr_poses[:, :2] - truth_at_dr[:, :2], axis=1)
    return SensorSimulationResult(
        truth=truth,
        measurements=measurements,
        dead_reckoning_time_s=dr_time_s,
        dead_reckoning_poses=dr_poses,
        position_rmse_m=float(np.sqrt(np.mean(position_error_m**2))),
        max_position_error_m=float(np.max(position_error_m)),
    )


def dead_reckon_from_encoders(
    measurements: list[Measurement],
    wheel_base_m: float,
    initial_pose: Pose2D = Pose2D(0.0, 0.0, 0.0),
) -> tuple[np.ndarray, np.ndarray]:
    encoder_measurements = [
        measurement for measurement in measurements if measurement.sensor_type == "encoder"
    ]
    if not encoder_measurements:
        raise ValueError("at least one encoder measurement is required")
    encoder_measurements = sorted(
        encoder_measurements, key=lambda measurement: measurement.true_time_s
    )
    pose = initial_pose
    poses = [pose]
    times = [encoder_measurements[0].true_time_s]
    previous_time_s = encoder_measurements[0].true_time_s
    previous_value = encoder_measurements[0].value
    for measurement in encoder_measurements[1:]:
        dt_s = measurement.true_time_s - previous_time_s
        if dt_s < 0:
            raise ValueError("encoder measurements must be time ordered")
        pose = step_differential_drive(
            pose,
            float(previous_value[0]),
            float(previous_value[1]),
            dt_s,
            wheel_base_m,
        )
        poses.append(pose)
        times.append(measurement.true_time_s)
        previous_time_s = measurement.true_time_s
        previous_value = measurement.value
    return (
        np.asarray(times),
        np.asarray([[pose.x_m, pose.y_m, pose.heading_rad] for pose in poses]),
    )


def interpolate_truth(truth: TrajectoryResult, query_time_s: np.ndarray) -> np.ndarray:
    query_time_s = np.asarray(query_time_s, dtype=float)
    x_m = np.interp(query_time_s, truth.time_s, truth.poses[:, 0])
    y_m = np.interp(query_time_s, truth.time_s, truth.poses[:, 1])
    heading_unwrapped = np.unwrap(truth.poses[:, 2])
    heading_rad = wrap_angle(np.interp(query_time_s, truth.time_s, heading_unwrapped))
    return np.column_stack([x_m, y_m, heading_rad])


def measurement_counts(measurements: list[Measurement]) -> dict[str, int]:
    counts: dict[str, int] = {}
    for measurement in measurements:
        counts[measurement.sensor_type] = counts.get(measurement.sensor_type, 0) + 1
    return counts


def save_plot(result: SensorSimulationResult, output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(3, 1, figsize=(10, 12), constrained_layout=True)
    trajectory_axis, heading_axis, sensor_axis = axes

    truth = result.truth
    gps_measurements = [
        measurement for measurement in result.measurements if measurement.sensor_type == "gps"
    ]
    compass_measurements = [
        measurement for measurement in result.measurements if measurement.sensor_type == "compass"
    ]
    gyro_measurements = [
        measurement for measurement in result.measurements if measurement.sensor_type == "gyro"
    ]

    trajectory_axis.plot(
        truth.poses[:, 0], truth.poses[:, 1], color="tab:blue", label="Ground truth"
    )
    trajectory_axis.plot(
        result.dead_reckoning_poses[:, 0],
        result.dead_reckoning_poses[:, 1],
        color="tab:orange",
        label="Encoder dead reckoning",
    )
    if gps_measurements:
        gps_values = np.asarray([measurement.value for measurement in gps_measurements])
        trajectory_axis.scatter(
            gps_values[:, 0],
            gps_values[:, 1],
            color="tab:green",
            s=22,
            alpha=0.75,
            label="GPS measurements",
        )
    trajectory_axis.set_title("Week 8: 2D Sensor Simulation")
    trajectory_axis.set_xlabel("Global x (m)")
    trajectory_axis.set_ylabel("Global y (m)")
    trajectory_axis.axis("equal")
    trajectory_axis.grid(alpha=0.25)
    trajectory_axis.legend()

    heading_axis.plot(truth.time_s, truth.poses[:, 2], color="tab:blue", label="True heading")
    if compass_measurements:
        heading_axis.scatter(
            [measurement.true_time_s for measurement in compass_measurements],
            [measurement.value[0] for measurement in compass_measurements],
            color="tab:purple",
            s=14,
            alpha=0.7,
            label="Compass",
        )
    heading_axis.plot(
        result.dead_reckoning_time_s,
        result.dead_reckoning_poses[:, 2],
        color="tab:orange",
        label="Encoder heading",
    )
    heading_axis.set_ylabel("Heading (rad)")
    heading_axis.grid(alpha=0.25)
    heading_axis.legend()

    if gyro_measurements:
        sensor_axis.scatter(
            [measurement.true_time_s for measurement in gyro_measurements],
            [measurement.value[0] for measurement in gyro_measurements],
            color="tab:red",
            s=8,
            alpha=0.6,
            label="Gyro yaw rate",
        )
    position_error_m = np.linalg.norm(
        result.dead_reckoning_poses[:, :2]
        - interpolate_truth(result.truth, result.dead_reckoning_time_s)[:, :2],
        axis=1,
    )
    sensor_axis.plot(
        result.dead_reckoning_time_s,
        position_error_m,
        color="tab:gray",
        linewidth=2,
        label="Dead-reckoning position error",
    )
    sensor_axis.set_xlabel("Time (s)")
    sensor_axis.set_ylabel("Yaw rate / error")
    sensor_axis.grid(alpha=0.25)
    sensor_axis.legend()

    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Simulate asynchronous 2D robot sensors.")
    parser.add_argument(
        "--scenario",
        choices=["mixed", "straight", "circle"],
        default="mixed",
    )
    parser.add_argument("--seed", type=int, default=88)
    parser.add_argument("--encoder-bias", type=float, default=0.015)
    parser.add_argument("--gyro-bias", type=float, default=0.006)
    parser.add_argument("--compass-bias", type=float, default=0.03)
    parser.add_argument("--gps-bias-x", type=float, default=0.18)
    parser.add_argument("--gps-bias-y", type=float, default=-0.12)
    parser.add_argument("--timestamp-jitter", type=float, default=0.0)
    parser.add_argument("--latency", type=float, default=0.0)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_08/artifacts/sensor_simulation.png"),
    )
    return parser.parse_args()


def scenario_commands(name: str) -> list[WheelCommand]:
    if name == "mixed":
        return default_commands()
    if name == "straight":
        return straight_commands()
    if name == "circle":
        return circle_commands()
    raise ValueError(f"unknown scenario: {name}")


def main() -> None:
    args = parse_args()
    sensor_config = SensorConfig(
        encoder_bias_mps=args.encoder_bias,
        gyro_bias_radps=args.gyro_bias,
        compass_bias_rad=args.compass_bias,
        gps_bias_m=(args.gps_bias_x, args.gps_bias_y),
        timestamp_jitter_std_s=args.timestamp_jitter,
        latency_s=args.latency,
        seed=args.seed,
    )
    result = run_sensor_simulation(
        commands=scenario_commands(args.scenario),
        sensor_config=sensor_config,
    )
    save_plot(result, args.output)
    counts = measurement_counts(result.measurements)

    print(f"Scenario: {args.scenario}")
    print(f"Measurements: {len(result.measurements)}")
    for sensor_type in ("encoder", "gyro", "compass", "gps"):
        print(f"{sensor_type.title()} measurements: {counts.get(sensor_type, 0)}")
    print(f"Dead-reckoning position RMSE: {result.position_rmse_m:.3f} m")
    print(f"Maximum position error: {result.max_position_error_m:.3f} m")
    print(f"Timestamp jitter std: {args.timestamp_jitter:.3f} s")
    print(f"Latency: {args.latency:.3f} s")
    print(f"Plot saved to: {args.output}")


def _sample_times(duration_s: float, rate_hz: float) -> np.ndarray:
    step_s = 1.0 / rate_hz
    count = int(np.floor((duration_s + 1e-9) / step_s)) + 1
    times = np.arange(count, dtype=float) * step_s
    return times[times <= duration_s + 1e-9]


def _timestamp(true_time_s: float, sensor_config: SensorConfig, rng: np.random.Generator) -> float:
    jitter_s = rng.normal(0.0, sensor_config.timestamp_jitter_std_s)
    return float(true_time_s + sensor_config.latency_s + jitter_s)


def _truth_pose_at(truth: TrajectoryResult, time_s: float) -> np.ndarray:
    return interpolate_truth(truth, np.asarray([time_s]))[0]


def _sample_encoder_measurements(
    truth: TrajectoryResult,
    commands: list[WheelCommand],
    sensor_config: SensorConfig,
    rng: np.random.Generator,
    duration_s: float,
) -> list[Measurement]:
    measurements = []
    covariance = np.eye(2) * sensor_config.encoder_noise_std_mps**2
    for true_time_s in _sample_times(duration_s, sensor_config.encoder_rate_hz):
        command = command_at_time(commands, float(true_time_s))
        value = np.array(
            [
                command.left_wheel_mps,
                command.right_wheel_mps,
            ],
            dtype=float,
        )
        value += sensor_config.encoder_bias_mps
        value += rng.normal(0.0, sensor_config.encoder_noise_std_mps, 2)
        measurements.append(
            Measurement(
                timestamp_s=_timestamp(float(true_time_s), sensor_config, rng),
                true_time_s=float(true_time_s),
                sensor_type="encoder",
                value=value,
                covariance=covariance.copy(),
            )
        )
    return measurements


def _sample_gyro_measurements(
    truth: TrajectoryResult,
    commands: list[WheelCommand],
    robot_config: RobotConfig,
    sensor_config: SensorConfig,
    rng: np.random.Generator,
    duration_s: float,
) -> list[Measurement]:
    del truth
    measurements = []
    covariance = np.array([[sensor_config.gyro_noise_std_radps**2]])
    for true_time_s in _sample_times(duration_s, sensor_config.gyro_rate_hz):
        command = command_at_time(commands, float(true_time_s))
        _, yaw_rate_radps = body_twist_from_wheels(
            command.left_wheel_mps, command.right_wheel_mps, robot_config.wheel_base_m
        )
        value = np.array(
            [
                yaw_rate_radps
                + sensor_config.gyro_bias_radps
                + rng.normal(0.0, sensor_config.gyro_noise_std_radps)
            ]
        )
        measurements.append(
            Measurement(
                timestamp_s=_timestamp(float(true_time_s), sensor_config, rng),
                true_time_s=float(true_time_s),
                sensor_type="gyro",
                value=value,
                covariance=covariance.copy(),
            )
        )
    return measurements


def _sample_compass_measurements(
    truth: TrajectoryResult,
    sensor_config: SensorConfig,
    rng: np.random.Generator,
    duration_s: float,
) -> list[Measurement]:
    measurements = []
    covariance = np.array([[sensor_config.compass_noise_std_rad**2]])
    for true_time_s in _sample_times(duration_s, sensor_config.compass_rate_hz):
        heading_rad = _truth_pose_at(truth, float(true_time_s))[2]
        value = np.array(
            [
                wrap_angle(
                    heading_rad
                    + sensor_config.compass_bias_rad
                    + rng.normal(0.0, sensor_config.compass_noise_std_rad)
                )
            ]
        )
        measurements.append(
            Measurement(
                timestamp_s=_timestamp(float(true_time_s), sensor_config, rng),
                true_time_s=float(true_time_s),
                sensor_type="compass",
                value=value,
                covariance=covariance.copy(),
            )
        )
    return measurements


def _sample_gps_measurements(
    truth: TrajectoryResult,
    sensor_config: SensorConfig,
    rng: np.random.Generator,
    duration_s: float,
) -> list[Measurement]:
    measurements = []
    covariance = np.eye(2) * sensor_config.gps_noise_std_m**2
    gps_bias_m = np.asarray(sensor_config.gps_bias_m, dtype=float)
    for true_time_s in _sample_times(duration_s, sensor_config.gps_rate_hz):
        pose = _truth_pose_at(truth, float(true_time_s))
        value = (
            pose[:2]
            + gps_bias_m
            + rng.normal(0.0, sensor_config.gps_noise_std_m, 2)
        )
        measurements.append(
            Measurement(
                timestamp_s=_timestamp(float(true_time_s), sensor_config, rng),
                true_time_s=float(true_time_s),
                sensor_type="gps",
                value=value,
                covariance=covariance.copy(),
            )
        )
    return measurements


if __name__ == "__main__":
    main()

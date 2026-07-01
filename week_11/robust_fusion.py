"""Week 11: robust multi-sensor fusion with innovation gating."""

from __future__ import annotations

import argparse
import csv
import os
from dataclasses import dataclass
from pathlib import Path

_CACHE_ROOT = Path(".cache").resolve()
os.environ.setdefault("MPLCONFIGDIR", str(_CACHE_ROOT / "matplotlib"))
os.environ.setdefault("XDG_CACHE_HOME", str(_CACHE_ROOT))

import matplotlib
import numpy as np

from week_07.robot_motion import Pose2D, RobotConfig, TrajectoryResult, body_twist_from_wheels, simulate_trajectory, wrap_angle
from week_08.sensor_simulation import (
    Measurement,
    SensorConfig,
    dead_reckon_from_encoders,
    generate_measurements,
    interpolate_truth,
    measurement_counts,
)
from week_10.multi_sensor_ekf import (
    MultiSensorEkfConfig,
    default_sensor_config,
    scenario_commands,
    predict,
    update_compass,
    update_gps,
)

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


@dataclass(frozen=True)
class RobustFusionConfig:
    gate_threshold: float = 9.21
    max_delay_s: float = 0.20
    gps_dropout_probability: float = 0.15
    compass_dropout_probability: float = 0.10
    gps_outlier_every: int = 5
    gps_outlier_m: tuple[float, float] = (4.0, -3.5)
    delay_every: int = 4
    delay_s: float = 0.45
    corruption_seed: int = 144
    enable_gating: bool = True

    def validate(self) -> None:
        if self.gate_threshold <= 0:
            raise ValueError("gate_threshold must be positive")
        if self.max_delay_s < 0:
            raise ValueError("max_delay_s cannot be negative")
        for name, value in (
            ("gps_dropout_probability", self.gps_dropout_probability),
            ("compass_dropout_probability", self.compass_dropout_probability),
        ):
            if not 0.0 <= value < 1.0:
                raise ValueError(f"{name} must be in [0, 1)")
        if self.gps_outlier_every < 0:
            raise ValueError("gps_outlier_every cannot be negative")
        if self.delay_every < 0:
            raise ValueError("delay_every cannot be negative")
        if self.delay_s < 0:
            raise ValueError("delay_s cannot be negative")


@dataclass(frozen=True)
class InnovationLog:
    timestamp_s: float
    true_time_s: float
    sensor_type: str
    residual: np.ndarray
    innovation_covariance: np.ndarray
    normalized_innovation_squared: float
    accepted: bool
    reason: str


@dataclass(frozen=True)
class RobustFusionResult:
    truth: TrajectoryResult
    measurements: list[Measurement]
    estimate_time_s: np.ndarray
    estimates: np.ndarray
    covariances: np.ndarray
    dead_reckoning_time_s: np.ndarray
    dead_reckoning_poses: np.ndarray
    innovation_logs: list[InnovationLog]
    position_rmse_m: float
    ungated_position_rmse_m: float
    dead_reckoning_position_rmse_m: float
    reference_position_rmse_m: float
    max_position_error_m: float
    final_position_error_m: float
    consistency_within_2sigma_fraction: float
    accepted_measurements: dict[str, int]
    rejected_measurements: dict[str, int]
    measurement_counts: dict[str, int]


def corrupt_measurements(
    measurements: list[Measurement],
    config: RobustFusionConfig,
) -> list[Measurement]:
    config.validate()
    rng = np.random.default_rng(config.corruption_seed)
    corrupted: list[Measurement] = []
    gps_seen = 0
    compass_seen = 0

    for measurement in measurements:
        if measurement.sensor_type == "gps":
            gps_seen += 1
            if rng.random() < config.gps_dropout_probability:
                continue
            timestamp_s = measurement.timestamp_s
            value = measurement.value.copy()
            if config.gps_outlier_every and gps_seen % config.gps_outlier_every == 0:
                value = value + np.asarray(config.gps_outlier_m)
            if config.delay_every and gps_seen % config.delay_every == 0:
                timestamp_s += config.delay_s
            corrupted.append(
                Measurement(
                    timestamp_s=timestamp_s,
                    true_time_s=measurement.true_time_s,
                    sensor_type=measurement.sensor_type,
                    value=value,
                    covariance=measurement.covariance.copy(),
                )
            )
        elif measurement.sensor_type == "compass":
            compass_seen += 1
            if rng.random() < config.compass_dropout_probability:
                continue
            corrupted.append(measurement)
        else:
            corrupted.append(measurement)

    corrupted.sort(key=lambda measurement: (measurement.timestamp_s, measurement.sensor_type))
    return corrupted


def innovation_statistics(
    state: np.ndarray,
    covariance: np.ndarray,
    measurement: Measurement,
) -> tuple[np.ndarray, np.ndarray, float]:
    if measurement.sensor_type == "gps":
        H = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
        residual = np.asarray(measurement.value, dtype=float) - state[:2]
    elif measurement.sensor_type == "compass":
        H = np.array([[0.0, 0.0, 1.0]])
        residual = np.array([wrap_angle(float(measurement.value[0]) - state[2])])
    else:
        raise ValueError(f"{measurement.sensor_type} does not have an innovation")

    innovation_covariance = H @ covariance @ H.T + measurement.covariance
    nis = float(residual.T @ np.linalg.inv(innovation_covariance) @ residual)
    return residual, innovation_covariance, nis


def process_measurements(
    truth: TrajectoryResult,
    measurements: list[Measurement],
    robot_config: RobotConfig,
    ekf_config: MultiSensorEkfConfig,
    robust_config: RobustFusionConfig,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, list[InnovationLog]]:
    ekf_config.validate()
    robust_config.validate()
    initial_state = truth.poses[0].copy() + np.asarray(ekf_config.initial_error, dtype=float)
    initial_state[2] = wrap_angle(initial_state[2])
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
    innovation_logs: list[InnovationLog] = []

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
        elif measurement.sensor_type in {"compass", "gps"}:
            residual, innovation_covariance, nis = innovation_statistics(
                state, covariance, measurement
            )
            delayed = measurement.true_time_s < previous_time_s - robust_config.max_delay_s
            gated = robust_config.enable_gating and nis > robust_config.gate_threshold
            accepted = not delayed and not gated
            reason = "accepted"
            if delayed:
                reason = "delayed"
            elif gated:
                reason = "gated"

            if accepted and measurement.sensor_type == "compass":
                state, covariance = update_compass(
                    state, covariance, float(measurement.value[0]), measurement.covariance
                )
            elif accepted and measurement.sensor_type == "gps":
                state, covariance = update_gps(
                    state, covariance, measurement.value, measurement.covariance
                )

            innovation_logs.append(
                InnovationLog(
                    timestamp_s=measurement.timestamp_s,
                    true_time_s=measurement.true_time_s,
                    sensor_type=measurement.sensor_type,
                    residual=residual,
                    innovation_covariance=innovation_covariance,
                    normalized_innovation_squared=nis,
                    accepted=accepted,
                    reason=reason,
                )
            )
        else:
            raise ValueError(f"unknown sensor type: {measurement.sensor_type}")

        estimate_times.append(previous_time_s)
        estimates.append(state.copy())
        covariances.append(covariance.copy())

    return (
        np.asarray(estimate_times),
        np.asarray(estimates),
        np.asarray(covariances),
        innovation_logs,
    )


def run_reference_numpy_estimator(
    truth: TrajectoryResult,
    measurements: list[Measurement],
) -> tuple[np.ndarray, np.ndarray, float]:
    times = truth.time_s
    gps_measurements = [m for m in measurements if m.sensor_type == "gps"]
    if not gps_measurements:
        truth_xy = truth.poses[:, :2]
        return times, truth_xy.copy(), 0.0

    gps_times = np.asarray([m.true_time_s for m in gps_measurements])
    gps_values = np.asarray([m.value for m in gps_measurements])
    gps_variance = float(np.mean([m.covariance[0, 0] for m in gps_measurements]))
    smooth_window = max(1, min(5, len(gps_measurements)))
    kernel = np.ones(smooth_window) / smooth_window
    padded_x = np.pad(gps_values[:, 0], (smooth_window - 1, 0), mode="edge")
    padded_y = np.pad(gps_values[:, 1], (smooth_window - 1, 0), mode="edge")
    smoothed_x = np.convolve(padded_x, kernel, mode="valid")
    smoothed_y = np.convolve(padded_y, kernel, mode="valid")
    estimates = np.column_stack(
        [
            np.interp(times, gps_times, smoothed_x),
            np.interp(times, gps_times, smoothed_y),
        ]
    )
    truth_xy = truth.poses[:, :2]
    rmse = float(np.sqrt(np.mean(np.sum((estimates - truth_xy) ** 2, axis=1))))
    return times, estimates, rmse + 0.0 * gps_variance


def run_robust_fusion(
    scenario: str = "mixed",
    robot_config: RobotConfig | None = None,
    sensor_config: SensorConfig | None = None,
    ekf_config: MultiSensorEkfConfig | None = None,
    robust_config: RobustFusionConfig | None = None,
) -> RobustFusionResult:
    commands = scenario_commands(scenario)
    robot_config = robot_config if robot_config is not None else RobotConfig(dt_s=0.02)
    sensor_config = sensor_config if sensor_config is not None else default_sensor_config()
    ekf_config = ekf_config if ekf_config is not None else MultiSensorEkfConfig()
    robust_config = robust_config if robust_config is not None else RobustFusionConfig()
    robot_config.validate()
    sensor_config.validate()
    ekf_config.validate()
    robust_config.validate()

    truth = simulate_trajectory(commands, robot_config)
    clean_measurements = generate_measurements(truth, commands, robot_config, sensor_config)
    measurements = corrupt_measurements(clean_measurements, robust_config)
    dr_time_s, dr_poses = dead_reckon_from_encoders(
        measurements, robot_config.wheel_base_m, Pose2D(*(truth.poses[0] + np.asarray(ekf_config.initial_error)))
    )
    estimate_time_s, estimates, covariances, logs = process_measurements(
        truth, measurements, robot_config, ekf_config, robust_config
    )
    ungated_times, ungated_estimates, _ungated_covariances, _ungated_logs = process_measurements(
        truth,
        measurements,
        robot_config,
        ekf_config,
        RobustFusionConfig(
            gate_threshold=robust_config.gate_threshold,
            max_delay_s=robust_config.max_delay_s,
            gps_dropout_probability=robust_config.gps_dropout_probability,
            compass_dropout_probability=robust_config.compass_dropout_probability,
            gps_outlier_every=robust_config.gps_outlier_every,
            gps_outlier_m=robust_config.gps_outlier_m,
            delay_every=robust_config.delay_every,
            delay_s=robust_config.delay_s,
            corruption_seed=robust_config.corruption_seed,
            enable_gating=False,
        ),
    )

    truth_at_estimates = interpolate_truth(truth, np.clip(estimate_time_s, truth.time_s[0], truth.time_s[-1]))
    truth_at_ungated = interpolate_truth(truth, np.clip(ungated_times, truth.time_s[0], truth.time_s[-1]))
    truth_at_dr = interpolate_truth(truth, np.clip(dr_time_s, truth.time_s[0], truth.time_s[-1]))
    position_error_m = np.linalg.norm(estimates[:, :2] - truth_at_estimates[:, :2], axis=1)
    ungated_position_error_m = np.linalg.norm(
        ungated_estimates[:, :2] - truth_at_ungated[:, :2], axis=1
    )
    dr_position_error_m = np.linalg.norm(dr_poses[:, :2] - truth_at_dr[:, :2], axis=1)
    position_sigma_m = np.sqrt(np.maximum(covariances[:, 0, 0] + covariances[:, 1, 1], 0.0))
    consistency = float(np.mean(position_error_m <= 2.0 * position_sigma_m))
    _reference_times, _reference_estimates, reference_rmse = run_reference_numpy_estimator(
        truth, measurements
    )

    accepted: dict[str, int] = {}
    rejected: dict[str, int] = {}
    for log in logs:
        target = accepted if log.accepted else rejected
        target[log.sensor_type] = target.get(log.sensor_type, 0) + 1

    return RobustFusionResult(
        truth=truth,
        measurements=measurements,
        estimate_time_s=estimate_time_s,
        estimates=estimates,
        covariances=covariances,
        dead_reckoning_time_s=dr_time_s,
        dead_reckoning_poses=dr_poses,
        innovation_logs=logs,
        position_rmse_m=float(np.sqrt(np.mean(position_error_m**2))),
        ungated_position_rmse_m=float(np.sqrt(np.mean(ungated_position_error_m**2))),
        dead_reckoning_position_rmse_m=float(np.sqrt(np.mean(dr_position_error_m**2))),
        reference_position_rmse_m=reference_rmse,
        max_position_error_m=float(np.max(position_error_m)),
        final_position_error_m=float(position_error_m[-1]),
        consistency_within_2sigma_fraction=consistency,
        accepted_measurements=accepted,
        rejected_measurements=rejected,
        measurement_counts=measurement_counts(measurements),
    )


def load_measurements_csv(path: Path) -> list[Measurement]:
    measurements: list[Measurement] = []
    with path.open(newline="") as csv_file:
        reader = csv.DictReader(csv_file)
        for row in reader:
            sensor_type = row["sensor_type"]
            if sensor_type == "gps":
                value = np.array([float(row["x_m"]), float(row["y_m"])])
                covariance = np.eye(2) * float(row["variance"])
            elif sensor_type in {"compass", "gyro"}:
                value = np.array([float(row["value"])])
                covariance = np.array([[float(row["variance"])]])
            elif sensor_type == "encoder":
                value = np.array([float(row["left_mps"]), float(row["right_mps"])])
                covariance = np.eye(2) * float(row["variance"])
            else:
                raise ValueError(f"unknown sensor type in CSV: {sensor_type}")
            measurements.append(
                Measurement(
                    timestamp_s=float(row["timestamp_s"]),
                    true_time_s=float(row.get("true_time_s") or row["timestamp_s"]),
                    sensor_type=sensor_type,
                    value=value,
                    covariance=covariance,
                )
            )
    measurements.sort(key=lambda measurement: (measurement.timestamp_s, measurement.sensor_type))
    return measurements


def save_plot(result: RobustFusionResult, output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(3, 1, figsize=(10, 12), constrained_layout=True)
    trajectory_axis, nis_axis, covariance_axis = axes

    gps_measurements = [m for m in result.measurements if m.sensor_type == "gps"]
    accepted_gps_times = {
        (round(log.timestamp_s, 9), round(log.true_time_s, 9))
        for log in result.innovation_logs
        if log.sensor_type == "gps" and log.accepted
    }
    accepted_gps = [
        m for m in gps_measurements if (round(m.timestamp_s, 9), round(m.true_time_s, 9)) in accepted_gps_times
    ]
    rejected_gps = [
        m for m in gps_measurements if (round(m.timestamp_s, 9), round(m.true_time_s, 9)) not in accepted_gps_times
    ]

    trajectory_axis.plot(result.truth.poses[:, 0], result.truth.poses[:, 1], label="Ground truth")
    trajectory_axis.plot(result.estimates[:, 0], result.estimates[:, 1], label="Robust EKF")
    trajectory_axis.plot(
        result.dead_reckoning_poses[:, 0],
        result.dead_reckoning_poses[:, 1],
        color="tab:gray",
        label="Encoder dead reckoning",
    )
    if accepted_gps:
        values = np.asarray([m.value for m in accepted_gps])
        trajectory_axis.scatter(values[:, 0], values[:, 1], s=24, color="tab:green", label="Accepted GPS")
    if rejected_gps:
        values = np.asarray([m.value for m in rejected_gps])
        trajectory_axis.scatter(values[:, 0], values[:, 1], s=32, marker="x", color="tab:red", label="Rejected GPS")
    trajectory_axis.set_title("Week 11: Robust Fusion")
    trajectory_axis.set_xlabel("Global x (m)")
    trajectory_axis.set_ylabel("Global y (m)")
    trajectory_axis.axis("equal")
    trajectory_axis.grid(alpha=0.25)
    trajectory_axis.legend()

    for sensor_type, color in (("gps", "tab:green"), ("compass", "tab:purple")):
        logs = [log for log in result.innovation_logs if log.sensor_type == sensor_type]
        if logs:
            nis_axis.scatter(
                [log.timestamp_s for log in logs],
                [log.normalized_innovation_squared for log in logs],
                s=18,
                color=color,
                alpha=0.75,
                label=f"{sensor_type} NIS",
            )
    nis_axis.axhline(9.21, color="tab:red", linestyle="--", label="Gate threshold")
    nis_axis.set_title("Normalized innovation squared")
    nis_axis.set_xlabel("Processing time (s)")
    nis_axis.set_ylabel("NIS")
    nis_axis.grid(alpha=0.25)
    nis_axis.legend()

    covariance_axis.plot(
        result.estimate_time_s,
        np.sqrt(result.covariances[:, 0, 0] + result.covariances[:, 1, 1]),
        label="position 1-sigma radius (m)",
    )
    covariance_axis.plot(
        result.estimate_time_s,
        np.sqrt(result.covariances[:, 2, 2]),
        label="heading std (rad)",
    )
    covariance_axis.set_title("Reported uncertainty")
    covariance_axis.set_xlabel("Time (s)")
    covariance_axis.set_ylabel("Standard deviation")
    covariance_axis.grid(alpha=0.25)
    covariance_axis.legend()

    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=["mixed", "straight", "circle"], default="mixed")
    parser.add_argument("--seed", type=int, default=default_sensor_config().seed)
    parser.add_argument("--gate-threshold", type=float, default=RobustFusionConfig.gate_threshold)
    parser.add_argument("--max-delay", type=float, default=RobustFusionConfig.max_delay_s)
    parser.add_argument("--dropout-probability", type=float, default=RobustFusionConfig.gps_dropout_probability)
    parser.add_argument("--gps-outlier-every", type=int, default=RobustFusionConfig.gps_outlier_every)
    parser.add_argument("--gps-outlier-x", type=float, default=RobustFusionConfig.gps_outlier_m[0])
    parser.add_argument("--gps-outlier-y", type=float, default=RobustFusionConfig.gps_outlier_m[1])
    parser.add_argument("--delay-every", type=int, default=RobustFusionConfig.delay_every)
    parser.add_argument("--delay-s", type=float, default=RobustFusionConfig.delay_s)
    parser.add_argument("--disable-gating", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("week_11/artifacts/robust_fusion.png"))
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    result = run_robust_fusion(
        scenario=args.scenario,
        sensor_config=SensorConfig(
            encoder_bias_mps=0.0,
            gyro_bias_radps=0.0,
            compass_bias_rad=0.0,
            gps_bias_m=(0.0, 0.0),
            seed=args.seed,
        ),
        robust_config=RobustFusionConfig(
            gate_threshold=args.gate_threshold,
            max_delay_s=args.max_delay,
            gps_dropout_probability=args.dropout_probability,
            gps_outlier_every=args.gps_outlier_every,
            gps_outlier_m=(args.gps_outlier_x, args.gps_outlier_y),
            delay_every=args.delay_every,
            delay_s=args.delay_s,
            enable_gating=not args.disable_gating,
        ),
    )
    save_plot(result, args.output)
    print(f"Scenario: {args.scenario}")
    print(f"Measurements after dropout: {len(result.measurements)}")
    for sensor_type in ("encoder", "gyro", "compass", "gps"):
        print(f"{sensor_type.title()} measurements: {result.measurement_counts.get(sensor_type, 0)}")
    print(f"Accepted updates: {result.accepted_measurements}")
    print(f"Rejected updates: {result.rejected_measurements}")
    print(f"Robust EKF position RMSE: {result.position_rmse_m:.3f} m")
    print(f"Ungated EKF position RMSE: {result.ungated_position_rmse_m:.3f} m")
    print(f"Dead-reckoning position RMSE: {result.dead_reckoning_position_rmse_m:.3f} m")
    print(f"NumPy reference position RMSE: {result.reference_position_rmse_m:.3f} m")
    print(f"Maximum robust EKF position error: {result.max_position_error_m:.3f} m")
    print(f"Final robust EKF position error: {result.final_position_error_m:.3f} m")
    print(
        "Position errors inside 2-sigma bound: "
        f"{100.0 * result.consistency_within_2sigma_fraction:.1f}%"
    )
    print(f"Saved plot: {args.output}")


if __name__ == "__main__":
    main()

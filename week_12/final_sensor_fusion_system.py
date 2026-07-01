"""Week 12: final asynchronous sensor fusion system evaluation."""

from __future__ import annotations

import argparse
import os
from dataclasses import dataclass
from pathlib import Path
from time import perf_counter

_CACHE_ROOT = Path(".cache").resolve()
os.environ.setdefault("MPLCONFIGDIR", str(_CACHE_ROOT / "matplotlib"))
os.environ.setdefault("XDG_CACHE_HOME", str(_CACHE_ROOT))

import matplotlib
import numpy as np

from week_08.sensor_simulation import SensorConfig, interpolate_truth
from week_10.multi_sensor_ekf import MultiSensorEkfConfig, default_sensor_config
from week_11.robust_fusion import (
    RobustFusionConfig,
    RobustFusionResult,
    run_robust_fusion,
)

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


SCENARIOS = ("mixed", "straight", "circle")


@dataclass(frozen=True)
class ScenarioReport:
    name: str
    result: RobustFusionResult
    runtime_s: float
    velocity_estimate_mps: np.ndarray
    velocity_truth_mps: np.ndarray
    velocity_rmse_mps: float
    heading_rmse_rad: float
    mean_gps_nis: float
    max_gps_nis: float


@dataclass(frozen=True)
class FinalSystemReport:
    scenarios: list[ScenarioReport]
    average_position_rmse_m: float
    average_velocity_rmse_mps: float
    average_heading_rmse_rad: float
    worst_position_error_m: float
    total_runtime_s: float
    accepted_updates: dict[str, int]
    rejected_updates: dict[str, int]
    measurement_counts: dict[str, int]


def estimate_planar_velocity(time_s: np.ndarray, poses: np.ndarray) -> np.ndarray:
    """Estimate planar speed components from timestamped pose estimates."""
    if len(time_s) != len(poses):
        raise ValueError("time_s and poses must have the same length")
    if len(time_s) < 2:
        return np.zeros((len(time_s), 2))

    velocity = np.zeros((len(time_s), 2))
    previous_dt = np.diff(time_s)
    if np.any(previous_dt < 0):
        raise ValueError("time_s must be nondecreasing")

    for index in range(1, len(time_s)):
        dt_s = time_s[index] - time_s[index - 1]
        if dt_s > 0:
            velocity[index] = (poses[index, :2] - poses[index - 1, :2]) / dt_s
        else:
            velocity[index] = velocity[index - 1]
    velocity[0] = velocity[1]
    return velocity


def _truth_velocity_at_estimates(result: RobustFusionResult) -> np.ndarray:
    truth_velocity = estimate_planar_velocity(result.truth.time_s, result.truth.poses)
    truth_vx = np.interp(result.estimate_time_s, result.truth.time_s, truth_velocity[:, 0])
    truth_vy = np.interp(result.estimate_time_s, result.truth.time_s, truth_velocity[:, 1])
    return np.column_stack([truth_vx, truth_vy])


def _scenario_report(
    name: str,
    sensor_config: SensorConfig,
    ekf_config: MultiSensorEkfConfig,
    robust_config: RobustFusionConfig,
) -> ScenarioReport:
    started_at = perf_counter()
    result = run_robust_fusion(
        scenario=name,
        sensor_config=sensor_config,
        ekf_config=ekf_config,
        robust_config=robust_config,
    )
    runtime_s = perf_counter() - started_at
    velocity_estimate = estimate_planar_velocity(result.estimate_time_s, result.estimates)
    velocity_truth = _truth_velocity_at_estimates(result)
    velocity_error = velocity_estimate - velocity_truth
    truth_at_estimates = interpolate_truth(
        result.truth,
        np.clip(result.estimate_time_s, result.truth.time_s[0], result.truth.time_s[-1]),
    )
    heading_error = np.unwrap(result.estimates[:, 2]) - np.unwrap(truth_at_estimates[:, 2])
    gps_nis = np.asarray(
        [
            log.normalized_innovation_squared
            for log in result.innovation_logs
            if log.sensor_type == "gps"
        ],
        dtype=float,
    )
    return ScenarioReport(
        name=name,
        result=result,
        runtime_s=runtime_s,
        velocity_estimate_mps=velocity_estimate,
        velocity_truth_mps=velocity_truth,
        velocity_rmse_mps=float(np.sqrt(np.mean(np.sum(velocity_error**2, axis=1)))),
        heading_rmse_rad=float(np.sqrt(np.mean(heading_error**2))),
        mean_gps_nis=float(np.mean(gps_nis)) if len(gps_nis) else 0.0,
        max_gps_nis=float(np.max(gps_nis)) if len(gps_nis) else 0.0,
    )


def _merge_counts(reports: list[ScenarioReport], field_name: str) -> dict[str, int]:
    counts: dict[str, int] = {}
    for report in reports:
        field = getattr(report.result, field_name)
        for sensor_type, count in field.items():
            counts[sensor_type] = counts.get(sensor_type, 0) + int(count)
    return counts


def run_final_system(
    scenarios: tuple[str, ...] = SCENARIOS,
    sensor_config: SensorConfig | None = None,
    ekf_config: MultiSensorEkfConfig | None = None,
    robust_config: RobustFusionConfig | None = None,
) -> FinalSystemReport:
    if not scenarios:
        raise ValueError("at least one scenario is required")
    sensor_config = sensor_config if sensor_config is not None else default_sensor_config()
    ekf_config = ekf_config if ekf_config is not None else MultiSensorEkfConfig()
    robust_config = robust_config if robust_config is not None else RobustFusionConfig()

    reports = [
        _scenario_report(name, sensor_config, ekf_config, robust_config)
        for name in scenarios
    ]
    return FinalSystemReport(
        scenarios=reports,
        average_position_rmse_m=float(
            np.mean([report.result.position_rmse_m for report in reports])
        ),
        average_velocity_rmse_mps=float(
            np.mean([report.velocity_rmse_mps for report in reports])
        ),
        average_heading_rmse_rad=float(
            np.mean([report.heading_rmse_rad for report in reports])
        ),
        worst_position_error_m=float(
            max(report.result.max_position_error_m for report in reports)
        ),
        total_runtime_s=float(sum(report.runtime_s for report in reports)),
        accepted_updates=_merge_counts(reports, "accepted_measurements"),
        rejected_updates=_merge_counts(reports, "rejected_measurements"),
        measurement_counts=_merge_counts(reports, "measurement_counts"),
    )


def save_plot(report: FinalSystemReport, output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(3, 1, figsize=(10, 12), constrained_layout=True)
    trajectory_axis, error_axis, residual_axis = axes

    for scenario in report.scenarios:
        result = scenario.result
        trajectory_axis.plot(
            result.truth.poses[:, 0],
            result.truth.poses[:, 1],
            linestyle="--",
            label=f"{scenario.name} truth",
        )
        trajectory_axis.plot(
            result.estimates[:, 0],
            result.estimates[:, 1],
            label=f"{scenario.name} robust EKF",
        )
        gps_measurements = [
            measurement for measurement in result.measurements if measurement.sensor_type == "gps"
        ]
        if gps_measurements:
            gps_values = np.asarray([measurement.value for measurement in gps_measurements])
            trajectory_axis.scatter(
                gps_values[:, 0],
                gps_values[:, 1],
                s=16,
                alpha=0.45,
                label=f"{scenario.name} raw GPS",
            )
        truth_at_estimates = interpolate_truth(
            result.truth,
            np.clip(result.estimate_time_s, result.truth.time_s[0], result.truth.time_s[-1]),
        )
        position_error_m = np.linalg.norm(
            result.estimates[:, :2] - truth_at_estimates[:, :2], axis=1
        )
        position_sigma_m = np.sqrt(
            np.maximum(result.covariances[:, 0, 0] + result.covariances[:, 1, 1], 0.0)
        )
        error_axis.plot(
            result.estimate_time_s,
            position_error_m,
            label=f"{scenario.name} position error",
        )
        error_axis.plot(
            result.estimate_time_s,
            2.0 * position_sigma_m,
            linestyle=":",
            label=f"{scenario.name} 2-sigma",
        )
        gps_logs = [
            log for log in result.innovation_logs if log.sensor_type == "gps"
        ]
        if gps_logs:
            residual_axis.scatter(
                [log.timestamp_s for log in gps_logs],
                [log.normalized_innovation_squared for log in gps_logs],
                s=18,
                alpha=0.70,
                label=f"{scenario.name} GPS NIS",
            )

    trajectory_axis.set_title("Week 12 final fusion system")
    trajectory_axis.set_xlabel("Global x (m)")
    trajectory_axis.set_ylabel("Global y (m)")
    trajectory_axis.axis("equal")
    trajectory_axis.grid(alpha=0.25)
    trajectory_axis.legend()

    error_axis.set_title("Position error against ground truth")
    error_axis.set_xlabel("Time (s)")
    error_axis.set_ylabel("Position error (m)")
    error_axis.grid(alpha=0.25)
    error_axis.legend()

    residual_axis.axhline(9.21, color="tab:red", linestyle="--", label="GPS gate")
    residual_axis.set_title("GPS residual consistency")
    residual_axis.set_xlabel("Processing time (s)")
    residual_axis.set_ylabel("NIS")
    residual_axis.grid(alpha=0.25)
    residual_axis.legend()

    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    default_sensors = default_sensor_config()
    parser.add_argument(
        "--scenario",
        action="append",
        choices=list(SCENARIOS),
        help="Scenario to run. Repeat to compare multiple scenarios.",
    )
    parser.add_argument("--seed", type=int, default=default_sensors.seed)
    parser.add_argument("--gps-std", type=float, default=default_sensors.gps_noise_std_m)
    parser.add_argument(
        "--dropout-probability",
        type=float,
        default=RobustFusionConfig.gps_dropout_probability,
    )
    parser.add_argument("--gate-threshold", type=float, default=RobustFusionConfig.gate_threshold)
    parser.add_argument("--disable-gating", action="store_true")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_12/artifacts/final_sensor_fusion_system.png"),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    scenarios = tuple(args.scenario) if args.scenario else SCENARIOS
    report = run_final_system(
        scenarios=scenarios,
        sensor_config=SensorConfig(
            encoder_bias_mps=0.0,
            gyro_bias_radps=0.0,
            compass_bias_rad=0.0,
            gps_bias_m=(0.0, 0.0),
            gps_noise_std_m=args.gps_std,
            seed=args.seed,
        ),
        robust_config=RobustFusionConfig(
            gate_threshold=args.gate_threshold,
            gps_dropout_probability=args.dropout_probability,
            enable_gating=not args.disable_gating,
        ),
    )
    save_plot(report, args.output)

    print(f"Scenarios: {', '.join(s.name for s in report.scenarios)}")
    print(f"Total measurements: {sum(report.measurement_counts.values())}")
    for sensor_type in ("encoder", "gyro", "compass", "gps"):
        print(
            f"{sensor_type.title()} measurements: "
            f"{report.measurement_counts.get(sensor_type, 0)}"
        )
    print(f"Accepted updates: {report.accepted_updates}")
    print(f"Rejected updates: {report.rejected_updates}")
    print(f"Average position RMSE: {report.average_position_rmse_m:.3f} m")
    print(f"Average velocity RMSE: {report.average_velocity_rmse_mps:.3f} m/s")
    print(f"Average heading RMSE: {report.average_heading_rmse_rad:.3f} rad")
    print(f"Worst position error: {report.worst_position_error_m:.3f} m")
    print(f"Total runtime: {report.total_runtime_s:.3f} s")
    for scenario in report.scenarios:
        print(
            f"{scenario.name}: position RMSE {scenario.result.position_rmse_m:.3f} m, "
            f"velocity RMSE {scenario.velocity_rmse_mps:.3f} m/s, "
            f"heading RMSE {scenario.heading_rmse_rad:.3f} rad, "
            f"max GPS NIS {scenario.max_gps_nis:.1f}"
        )
    print(f"Saved plot: {args.output}")


if __name__ == "__main__":
    main()

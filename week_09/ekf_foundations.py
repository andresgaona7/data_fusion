"""Week 9: Extended Kalman Filter foundations for a 2D robot."""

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
    simulate_trajectory,
    wrap_angle,
)

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


@dataclass(frozen=True)
class EkfConfig:
    process_std_x_m: float = 0.025
    process_std_y_m: float = 0.025
    process_std_heading_rad: float = 0.015
    gps_std_m: float = 0.35
    gps_rate_hz: float = 1.0
    seed: int = 99

    def validate(self) -> None:
        for name, value in (
            ("process_std_x_m", self.process_std_x_m),
            ("process_std_y_m", self.process_std_y_m),
            ("process_std_heading_rad", self.process_std_heading_rad),
            ("gps_std_m", self.gps_std_m),
            ("gps_rate_hz", self.gps_rate_hz),
        ):
            if value <= 0:
                raise ValueError(f"{name} must be positive")


@dataclass(frozen=True)
class EkfResult:
    truth: TrajectoryResult
    estimates: np.ndarray
    covariances: np.ndarray
    gps_times_s: np.ndarray
    gps_measurements: np.ndarray
    position_rmse_m: float
    max_position_error_m: float
    final_position_error_m: float
    final_heading_error_rad: float
    max_jacobian_error: float


def default_commands() -> list[WheelCommand]:
    return [
        WheelCommand(0.60, 0.60, 4.0),
        WheelCommand(0.35, 0.80, 5.0),
        WheelCommand(0.70, 0.30, 4.0),
        WheelCommand(0.55, 0.55, 3.0),
    ]


def motion_model(
    state: np.ndarray,
    left_wheel_mps: float,
    right_wheel_mps: float,
    dt_s: float,
    wheel_base_m: float,
) -> np.ndarray:
    """Predict [x, y, heading] with a first-order nonlinear motion model."""
    if dt_s <= 0:
        raise ValueError("dt_s must be positive")
    if wheel_base_m <= 0:
        raise ValueError("wheel_base_m must be positive")
    x_m, y_m, heading_rad = np.asarray(state, dtype=float)
    forward_mps = 0.5 * (left_wheel_mps + right_wheel_mps)
    yaw_rate_radps = (right_wheel_mps - left_wheel_mps) / wheel_base_m
    return np.array(
        [
            x_m + forward_mps * dt_s * np.cos(heading_rad),
            y_m + forward_mps * dt_s * np.sin(heading_rad),
            wrap_angle(heading_rad + yaw_rate_radps * dt_s),
        ]
    )


def motion_jacobian(
    state: np.ndarray,
    left_wheel_mps: float,
    right_wheel_mps: float,
    dt_s: float,
    wheel_base_m: float,
) -> np.ndarray:
    """Return df/dx for the nonlinear motion model."""
    del wheel_base_m
    heading_rad = float(state[2])
    forward_mps = 0.5 * (left_wheel_mps + right_wheel_mps)
    distance_m = forward_mps * dt_s
    return np.array(
        [
            [1.0, 0.0, -distance_m * np.sin(heading_rad)],
            [0.0, 1.0, distance_m * np.cos(heading_rad)],
            [0.0, 0.0, 1.0],
        ]
    )


def gps_observation_model(state: np.ndarray) -> np.ndarray:
    return np.asarray(state, dtype=float)[:2]


def gps_jacobian() -> np.ndarray:
    return np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])


def numerical_jacobian(
    function,
    state: np.ndarray,
    epsilon: float = 1e-6,
) -> np.ndarray:
    state = np.asarray(state, dtype=float)
    baseline = np.asarray(function(state), dtype=float)
    jacobian = np.zeros((baseline.size, state.size))
    for index in range(state.size):
        step = np.zeros_like(state)
        step[index] = epsilon
        plus = np.asarray(function(state + step), dtype=float)
        minus = np.asarray(function(state - step), dtype=float)
        jacobian[:, index] = (plus - minus) / (2.0 * epsilon)
    return jacobian


def ekf_predict(
    state: np.ndarray,
    covariance: np.ndarray,
    left_wheel_mps: float,
    right_wheel_mps: float,
    dt_s: float,
    robot_config: RobotConfig,
    process_covariance: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    predicted_state = motion_model(
        state,
        left_wheel_mps,
        right_wheel_mps,
        dt_s,
        robot_config.wheel_base_m,
    )
    F = motion_jacobian(
        state,
        left_wheel_mps,
        right_wheel_mps,
        dt_s,
        robot_config.wheel_base_m,
    )
    predicted_covariance = F @ covariance @ F.T + process_covariance
    return predicted_state, predicted_covariance


def ekf_update_gps(
    state: np.ndarray,
    covariance: np.ndarray,
    measurement_xy_m: np.ndarray,
    measurement_covariance: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    H = gps_jacobian()
    innovation = np.asarray(measurement_xy_m, dtype=float) - gps_observation_model(state)
    innovation_covariance = H @ covariance @ H.T + measurement_covariance
    kalman_gain = covariance @ H.T @ np.linalg.inv(innovation_covariance)
    updated_state = state + kalman_gain @ innovation
    updated_state[2] = wrap_angle(updated_state[2])
    identity = np.eye(covariance.shape[0])
    updated_covariance = (identity - kalman_gain @ H) @ covariance
    return updated_state, 0.5 * (updated_covariance + updated_covariance.T)


def run_ekf_foundations(
    commands: list[WheelCommand] | None = None,
    robot_config: RobotConfig | None = None,
    ekf_config: EkfConfig | None = None,
    initial_error: tuple[float, float, float] = (0.25, -0.20, 0.12),
) -> EkfResult:
    commands = commands if commands is not None else default_commands()
    robot_config = robot_config if robot_config is not None else RobotConfig(dt_s=0.05)
    ekf_config = ekf_config if ekf_config is not None else EkfConfig()
    robot_config.validate()
    ekf_config.validate()

    truth = simulate_trajectory(commands, robot_config)
    rng = np.random.default_rng(ekf_config.seed)
    gps_times_s, gps_measurements = generate_gps_measurements(truth, ekf_config, rng)

    process_covariance = np.diag(
        [
            ekf_config.process_std_x_m**2,
            ekf_config.process_std_y_m**2,
            ekf_config.process_std_heading_rad**2,
        ]
    )
    gps_covariance = np.eye(2) * ekf_config.gps_std_m**2

    state = truth.poses[0].copy() + np.asarray(initial_error, dtype=float)
    state[2] = wrap_angle(state[2])
    covariance = np.diag([0.35**2, 0.35**2, 0.20**2])
    estimates = [state.copy()]
    covariances = [covariance.copy()]
    gps_index = 0
    max_jacobian_error = 0.0

    for step_index in range(1, truth.time_s.size):
        dt_s = float(truth.time_s[step_index] - truth.time_s[step_index - 1])
        left_wheel_mps = float(truth.left_wheel_mps[step_index - 1])
        right_wheel_mps = float(truth.right_wheel_mps[step_index - 1])
        numeric_F = numerical_jacobian(
            lambda x: motion_model(
                x,
                left_wheel_mps,
                right_wheel_mps,
                dt_s,
                robot_config.wheel_base_m,
            ),
            state,
        )
        analytic_F = motion_jacobian(
            state,
            left_wheel_mps,
            right_wheel_mps,
            dt_s,
            robot_config.wheel_base_m,
        )
        max_jacobian_error = max(
            max_jacobian_error, float(np.max(np.abs(analytic_F - numeric_F)))
        )
        state, covariance = ekf_predict(
            state,
            covariance,
            left_wheel_mps,
            right_wheel_mps,
            dt_s,
            robot_config,
            process_covariance,
        )
        current_time_s = truth.time_s[step_index]
        while gps_index < gps_times_s.size and gps_times_s[gps_index] <= current_time_s + 1e-12:
            state, covariance = ekf_update_gps(
                state,
                covariance,
                gps_measurements[gps_index],
                gps_covariance,
            )
            gps_index += 1
        estimates.append(state.copy())
        covariances.append(covariance.copy())

    estimates_array = np.asarray(estimates)
    covariances_array = np.asarray(covariances)
    position_error_m = np.linalg.norm(estimates_array[:, :2] - truth.poses[:, :2], axis=1)
    heading_error_rad = wrap_angle(estimates_array[:, 2] - truth.poses[:, 2])
    return EkfResult(
        truth=truth,
        estimates=estimates_array,
        covariances=covariances_array,
        gps_times_s=gps_times_s,
        gps_measurements=gps_measurements,
        position_rmse_m=float(np.sqrt(np.mean(position_error_m**2))),
        max_position_error_m=float(np.max(position_error_m)),
        final_position_error_m=float(position_error_m[-1]),
        final_heading_error_rad=float(heading_error_rad[-1]),
        max_jacobian_error=max_jacobian_error,
    )


def generate_gps_measurements(
    truth: TrajectoryResult,
    ekf_config: EkfConfig,
    rng: np.random.Generator,
) -> tuple[np.ndarray, np.ndarray]:
    sample_period_s = 1.0 / ekf_config.gps_rate_hz
    gps_times_s = np.arange(0.0, truth.time_s[-1] + 1e-12, sample_period_s)
    true_x_m = np.interp(gps_times_s, truth.time_s, truth.poses[:, 0])
    true_y_m = np.interp(gps_times_s, truth.time_s, truth.poses[:, 1])
    noise = rng.normal(0.0, ekf_config.gps_std_m, size=(gps_times_s.size, 2))
    return gps_times_s, np.column_stack([true_x_m, true_y_m]) + noise


def save_plot(result: EkfResult, output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(3, 1, figsize=(10, 12), constrained_layout=True)
    trajectory_axis, error_axis, covariance_axis = axes

    truth = result.truth
    trajectory_axis.plot(
        truth.poses[:, 0], truth.poses[:, 1], color="tab:blue", label="Ground truth"
    )
    trajectory_axis.plot(
        result.estimates[:, 0],
        result.estimates[:, 1],
        color="tab:orange",
        label="EKF estimate",
    )
    trajectory_axis.scatter(
        result.gps_measurements[:, 0],
        result.gps_measurements[:, 1],
        color="tab:green",
        s=22,
        alpha=0.7,
        label="GPS measurements",
    )
    trajectory_axis.set_title("Week 9: EKF Foundations")
    trajectory_axis.set_xlabel("Global x (m)")
    trajectory_axis.set_ylabel("Global y (m)")
    trajectory_axis.axis("equal")
    trajectory_axis.grid(alpha=0.25)
    trajectory_axis.legend()

    position_error_m = np.linalg.norm(result.estimates[:, :2] - truth.poses[:, :2], axis=1)
    heading_error_rad = wrap_angle(result.estimates[:, 2] - truth.poses[:, 2])
    error_axis.plot(truth.time_s, position_error_m, color="tab:red", label="Position error")
    error_axis.plot(
        truth.time_s,
        np.abs(heading_error_rad),
        color="tab:purple",
        label="Heading error",
    )
    error_axis.set_title("Estimation error")
    error_axis.set_xlabel("Time (s)")
    error_axis.set_ylabel("Error (m or rad)")
    error_axis.grid(alpha=0.25)
    error_axis.legend()

    std_x_m = np.sqrt(result.covariances[:, 0, 0])
    std_y_m = np.sqrt(result.covariances[:, 1, 1])
    std_heading_rad = np.sqrt(result.covariances[:, 2, 2])
    covariance_axis.plot(truth.time_s, std_x_m, label="x std (m)")
    covariance_axis.plot(truth.time_s, std_y_m, label="y std (m)")
    covariance_axis.plot(truth.time_s, std_heading_rad, label="heading std (rad)")
    covariance_axis.set_title("EKF uncertainty")
    covariance_axis.set_xlabel("Time (s)")
    covariance_axis.set_ylabel("Standard deviation")
    covariance_axis.grid(alpha=0.25)
    covariance_axis.legend()

    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--gps-std",
        type=float,
        default=EkfConfig.gps_std_m,
        help="GPS measurement standard deviation in meters.",
    )
    parser.add_argument(
        "--process-std",
        type=float,
        default=EkfConfig.process_std_x_m,
        help="Shared process-noise standard deviation for x and y in meters.",
    )
    parser.add_argument(
        "--heading-process-std",
        type=float,
        default=EkfConfig.process_std_heading_rad,
        help="Process-noise standard deviation for heading in radians.",
    )
    parser.add_argument(
        "--gps-rate",
        type=float,
        default=EkfConfig.gps_rate_hz,
        help="GPS update rate in Hz.",
    )
    parser.add_argument("--seed", type=int, default=EkfConfig.seed)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_09/artifacts/ekf_foundations.png"),
        help="Path to save the generated plot.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    result = run_ekf_foundations(
        ekf_config=EkfConfig(
            process_std_x_m=args.process_std,
            process_std_y_m=args.process_std,
            process_std_heading_rad=args.heading_process_std,
            gps_std_m=args.gps_std,
            gps_rate_hz=args.gps_rate,
            seed=args.seed,
        )
    )
    save_plot(result, args.output)
    print(f"GPS measurements: {result.gps_measurements.shape[0]}")
    print(f"Position RMSE: {result.position_rmse_m:.3f} m")
    print(f"Maximum position error: {result.max_position_error_m:.3f} m")
    print(f"Final position error: {result.final_position_error_m:.3f} m")
    print(f"Final heading error: {result.final_heading_error_rad:.3f} rad")
    print(f"Maximum Jacobian check error: {result.max_jacobian_error:.3e}")
    print(f"Saved plot: {args.output}")


if __name__ == "__main__":
    main()

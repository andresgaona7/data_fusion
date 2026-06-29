"""Week 7: 2D coordinate frames and differential-drive motion."""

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
class Pose2D:
    x_m: float
    y_m: float
    heading_rad: float


@dataclass(frozen=True)
class WheelCommand:
    left_wheel_mps: float
    right_wheel_mps: float
    duration_s: float


@dataclass(frozen=True)
class RobotConfig:
    wheel_base_m: float = 0.55
    dt_s: float = 0.02

    def validate(self) -> None:
        if self.wheel_base_m <= 0:
            raise ValueError("wheel_base_m must be positive")
        if self.dt_s <= 0:
            raise ValueError("dt_s must be positive")


@dataclass(frozen=True)
class TrajectoryResult:
    time_s: np.ndarray
    poses: np.ndarray
    left_wheel_mps: np.ndarray
    right_wheel_mps: np.ndarray


def wrap_angle(angle_rad: float | np.ndarray) -> float | np.ndarray:
    """Wrap angle(s) to [-pi, pi)."""
    wrapped = (np.asarray(angle_rad) + np.pi) % (2.0 * np.pi) - np.pi
    if np.isscalar(angle_rad):
        return float(wrapped)
    return wrapped


def rotation_matrix(heading_rad: float) -> np.ndarray:
    """Return the 2D rotation from robot frame to global frame."""
    c = np.cos(heading_rad)
    s = np.sin(heading_rad)
    return np.array([[c, -s], [s, c]])


def robot_to_global(points_robot: np.ndarray, pose: Pose2D) -> np.ndarray:
    """Transform 2D point(s) from robot frame to global frame."""
    points = _points_array(points_robot)
    translation = np.array([pose.x_m, pose.y_m])
    transformed = points @ rotation_matrix(pose.heading_rad).T + translation
    return _restore_point_shape(points_robot, transformed)


def global_to_robot(points_global: np.ndarray, pose: Pose2D) -> np.ndarray:
    """Transform 2D point(s) from global frame to robot frame."""
    points = _points_array(points_global)
    translation = np.array([pose.x_m, pose.y_m])
    transformed = (points - translation) @ rotation_matrix(pose.heading_rad)
    return _restore_point_shape(points_global, transformed)


def body_twist_from_wheels(
    left_wheel_mps: float, right_wheel_mps: float, wheel_base_m: float
) -> tuple[float, float]:
    """Return forward velocity and yaw rate for a differential-drive robot."""
    if wheel_base_m <= 0:
        raise ValueError("wheel_base_m must be positive")
    forward_mps = 0.5 * (right_wheel_mps + left_wheel_mps)
    yaw_rate_radps = (right_wheel_mps - left_wheel_mps) / wheel_base_m
    return forward_mps, yaw_rate_radps


def step_differential_drive(
    pose: Pose2D,
    left_wheel_mps: float,
    right_wheel_mps: float,
    dt_s: float,
    wheel_base_m: float,
) -> Pose2D:
    """Advance pose using exact integration for constant wheel speeds."""
    if dt_s <= 0:
        raise ValueError("dt_s must be positive")
    forward_mps, yaw_rate_radps = body_twist_from_wheels(
        left_wheel_mps, right_wheel_mps, wheel_base_m
    )

    if abs(yaw_rate_radps) < 1e-12:
        dx = forward_mps * dt_s * np.cos(pose.heading_rad)
        dy = forward_mps * dt_s * np.sin(pose.heading_rad)
    else:
        next_heading = pose.heading_rad + yaw_rate_radps * dt_s
        radius_m = forward_mps / yaw_rate_radps
        dx = radius_m * (np.sin(next_heading) - np.sin(pose.heading_rad))
        dy = -radius_m * (np.cos(next_heading) - np.cos(pose.heading_rad))

    return Pose2D(
        x_m=pose.x_m + dx,
        y_m=pose.y_m + dy,
        heading_rad=wrap_angle(pose.heading_rad + yaw_rate_radps * dt_s),
    )


def simulate_trajectory(
    commands: list[WheelCommand],
    config: RobotConfig,
    initial_pose: Pose2D = Pose2D(0.0, 0.0, 0.0),
) -> TrajectoryResult:
    """Simulate a differential-drive trajectory from wheel commands."""
    config.validate()
    if not commands:
        raise ValueError("commands cannot be empty")

    poses = [initial_pose]
    times = [0.0]
    left_history = [commands[0].left_wheel_mps]
    right_history = [commands[0].right_wheel_mps]
    current_pose = initial_pose
    current_time = 0.0
    for command in commands:
        if command.duration_s <= 0:
            raise ValueError("command duration_s must be positive")
        steps = int(np.ceil(command.duration_s / config.dt_s))
        for step in range(steps):
            dt_s = min(config.dt_s, command.duration_s - step * config.dt_s)
            if dt_s <= 1e-12:
                continue
            current_pose = step_differential_drive(
                current_pose,
                command.left_wheel_mps,
                command.right_wheel_mps,
                dt_s,
                config.wheel_base_m,
            )
            current_time += dt_s
            poses.append(current_pose)
            times.append(current_time)
            left_history.append(command.left_wheel_mps)
            right_history.append(command.right_wheel_mps)

    pose_array = np.array([[p.x_m, p.y_m, p.heading_rad] for p in poses])
    return TrajectoryResult(
        time_s=np.asarray(times),
        poses=pose_array,
        left_wheel_mps=np.asarray(left_history),
        right_wheel_mps=np.asarray(right_history),
    )


def default_commands() -> list[WheelCommand]:
    """Return a trajectory with straight, curved, and in-place motion."""
    return [
        WheelCommand(0.65, 0.65, 4.0),
        WheelCommand(0.35, 0.80, 5.0),
        WheelCommand(0.55, -0.55, 2.0),
        WheelCommand(0.90, 0.45, 4.0),
        WheelCommand(0.55, 0.55, 3.0),
    ]


def save_plot(result: TrajectoryResult, output_path: Path) -> None:
    """Save trajectory, heading, and wheel-speed plots."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(3, 1, figsize=(10, 12), constrained_layout=True)
    trajectory_axis, heading_axis, wheel_axis = axes

    x_m = result.poses[:, 0]
    y_m = result.poses[:, 1]
    heading_rad = result.poses[:, 2]

    trajectory_axis.plot(x_m, y_m, color="tab:blue", linewidth=2, label="Path")
    stride = max(1, result.poses.shape[0] // 28)
    trajectory_axis.quiver(
        x_m[::stride],
        y_m[::stride],
        np.cos(heading_rad[::stride]),
        np.sin(heading_rad[::stride]),
        angles="xy",
        scale_units="xy",
        scale=5.5,
        color="tab:orange",
        width=0.004,
        label="Heading",
    )
    robot_shape = np.array([[0.35, 0.0], [-0.22, 0.16], [-0.22, -0.16], [0.35, 0.0]])
    start_shape = robot_to_global(robot_shape, Pose2D(*result.poses[0]))
    end_shape = robot_to_global(robot_shape, Pose2D(*result.poses[-1]))
    trajectory_axis.plot(start_shape[:, 0], start_shape[:, 1], color="tab:green", label="Start pose")
    trajectory_axis.plot(end_shape[:, 0], end_shape[:, 1], color="tab:red", label="End pose")
    trajectory_axis.set_title("Week 7: 2D Differential-Drive Motion")
    trajectory_axis.set_xlabel("Global x (m)")
    trajectory_axis.set_ylabel("Global y (m)")
    trajectory_axis.axis("equal")
    trajectory_axis.grid(alpha=0.25)
    trajectory_axis.legend()

    heading_axis.plot(result.time_s, heading_rad, color="tab:purple")
    heading_axis.set_ylabel("Heading (rad)")
    heading_axis.grid(alpha=0.25)

    wheel_axis.plot(result.time_s, result.left_wheel_mps, label="Left wheel", color="tab:blue")
    wheel_axis.plot(result.time_s, result.right_wheel_mps, label="Right wheel", color="tab:orange")
    wheel_axis.set_xlabel("Time (s)")
    wheel_axis.set_ylabel("Wheel speed (m/s)")
    wheel_axis.grid(alpha=0.25)
    wheel_axis.legend()

    figure.savefig(output_path, dpi=150)
    plt.close(figure)


def _points_array(points: np.ndarray) -> np.ndarray:
    points = np.asarray(points, dtype=float)
    if points.shape == (2,):
        return points.reshape(1, 2)
    if points.ndim == 2 and points.shape[1] == 2:
        return points
    raise ValueError("points must have shape (2,) or (N, 2)")


def _restore_point_shape(original: np.ndarray, transformed: np.ndarray) -> np.ndarray:
    original_array = np.asarray(original)
    if original_array.shape == (2,):
        return transformed.reshape(2)
    return transformed


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Simulate 2D differential-drive robot motion."
    )
    parser.add_argument("--wheel-base", type=float, default=0.55)
    parser.add_argument("--dt", type=float, default=0.02)
    parser.add_argument(
        "--scenario",
        choices=["mixed", "straight", "circle", "turn-in-place"],
        default="mixed",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("week_07/artifacts/robot_motion.png"),
    )
    return parser.parse_args()


def scenario_commands(name: str) -> list[WheelCommand]:
    if name == "mixed":
        return default_commands()
    if name == "straight":
        return [WheelCommand(0.7, 0.7, 6.0)]
    if name == "circle":
        return [WheelCommand(0.35, 0.75, 8.0)]
    if name == "turn-in-place":
        return [WheelCommand(-0.45, 0.45, 4.0)]
    raise ValueError(f"unknown scenario: {name}")


def main() -> None:
    args = parse_args()
    config = RobotConfig(wheel_base_m=args.wheel_base, dt_s=args.dt)
    result = simulate_trajectory(scenario_commands(args.scenario), config)
    save_plot(result, args.output)

    final_pose = result.poses[-1]
    path_length_m = float(
        np.sum(np.linalg.norm(np.diff(result.poses[:, :2], axis=0), axis=1))
    )
    print(f"Scenario: {args.scenario}")
    print(f"Samples: {result.time_s.size}")
    print(f"Path length: {path_length_m:.3f} m")
    print(
        "Final pose: "
        f"x={final_pose[0]:.3f} m, y={final_pose[1]:.3f} m, "
        f"heading={final_pose[2]:.3f} rad"
    )
    print(f"Plot saved to: {args.output}")


if __name__ == "__main__":
    main()

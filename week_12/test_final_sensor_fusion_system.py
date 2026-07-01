import numpy as np
import pytest

from week_08.sensor_simulation import SensorConfig
from week_11.robust_fusion import RobustFusionConfig
from week_12.final_sensor_fusion_system import estimate_planar_velocity, run_final_system


def test_estimate_planar_velocity_handles_repeated_processing_timestamps() -> None:
    time_s = np.array([0.0, 0.5, 0.5, 1.0])
    poses = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.5, 0.5, 0.0],
        ]
    )

    velocity = estimate_planar_velocity(time_s, poses)

    assert np.allclose(velocity[0], [2.0, 0.0])
    assert np.allclose(velocity[2], velocity[1])
    assert np.allclose(velocity[3], [1.0, 1.0])


def test_estimate_planar_velocity_rejects_mismatched_lengths() -> None:
    with pytest.raises(ValueError, match="same length"):
        estimate_planar_velocity(np.array([0.0, 1.0]), np.zeros((1, 3)))


def test_final_system_aggregates_multiple_scenarios() -> None:
    report = run_final_system(
        scenarios=("straight", "circle"),
        sensor_config=SensorConfig(
            encoder_bias_mps=0.0,
            gyro_bias_radps=0.0,
            compass_bias_rad=0.0,
            gps_bias_m=(0.0, 0.0),
            seed=5,
        ),
        robust_config=RobustFusionConfig(
            gps_dropout_probability=0.0,
            compass_dropout_probability=0.0,
            gps_outlier_every=4,
            delay_every=0,
        ),
    )

    assert [scenario.name for scenario in report.scenarios] == ["straight", "circle"]
    assert 0.0 < report.average_position_rmse_m < 0.5
    assert 0.0 < report.average_velocity_rmse_mps < 0.5
    assert report.worst_position_error_m > 0.0
    assert report.measurement_counts["gps"] > 0
    assert report.accepted_updates["gps"] > 0
    assert report.rejected_updates["gps"] > 0


def test_final_system_reports_dropout_and_runtime_metrics() -> None:
    report = run_final_system(
        scenarios=("mixed",),
        sensor_config=SensorConfig(
            encoder_bias_mps=0.0,
            gyro_bias_radps=0.0,
            compass_bias_rad=0.0,
            gps_bias_m=(0.0, 0.0),
            seed=9,
        ),
        robust_config=RobustFusionConfig(
            gps_dropout_probability=0.30,
            compass_dropout_probability=0.20,
            gps_outlier_every=3,
            delay_every=2,
            delay_s=0.5,
            max_delay_s=0.1,
        ),
    )

    scenario = report.scenarios[0]
    assert report.total_runtime_s >= 0.0
    assert scenario.velocity_estimate_mps.shape == scenario.velocity_truth_mps.shape
    assert scenario.heading_rmse_rad >= 0.0
    assert report.rejected_updates.get("gps", 0) > 0

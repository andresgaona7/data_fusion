import numpy as np
import pytest

from week_08.sensor_simulation import SensorConfig
from week_11.robust_fusion import (
    RobustFusionConfig,
    corrupt_measurements,
    innovation_statistics,
    run_robust_fusion,
)


def test_innovation_statistics_reports_large_gps_outlier() -> None:
    result = run_robust_fusion(
        sensor_config=SensorConfig(gps_bias_m=(0.0, 0.0), seed=7),
        robust_config=RobustFusionConfig(
            gps_dropout_probability=0.0,
            compass_dropout_probability=0.0,
            gps_outlier_every=0,
            delay_every=0,
        ),
    )
    gps_measurement = next(
        measurement for measurement in result.measurements if measurement.sensor_type == "gps"
    )
    outlier = type(gps_measurement)(
        timestamp_s=gps_measurement.timestamp_s,
        true_time_s=gps_measurement.true_time_s,
        sensor_type=gps_measurement.sensor_type,
        value=gps_measurement.value + np.array([8.0, -6.0]),
        covariance=gps_measurement.covariance,
    )

    _residual, _innovation_covariance, nis = innovation_statistics(
        result.estimates[0], result.covariances[0], outlier
    )

    assert nis > 9.21


def test_corruption_drops_delays_and_offsets_gps_measurements() -> None:
    clean = run_robust_fusion(
        robust_config=RobustFusionConfig(
            gps_dropout_probability=0.0,
            compass_dropout_probability=0.0,
            gps_outlier_every=0,
            delay_every=0,
        )
    ).measurements

    corrupted = corrupt_measurements(
        clean,
        RobustFusionConfig(
            gps_dropout_probability=0.0,
            compass_dropout_probability=0.0,
            gps_outlier_every=2,
            gps_outlier_m=(2.0, 0.0),
            delay_every=2,
            delay_s=0.5,
            corruption_seed=4,
        ),
    )

    clean_gps = [measurement for measurement in clean if measurement.sensor_type == "gps"]
    corrupted_gps = [
        measurement for measurement in corrupted if measurement.sensor_type == "gps"
    ]

    assert len(corrupted_gps) == len(clean_gps)
    assert any(
        measurement.timestamp_s > measurement.true_time_s for measurement in corrupted_gps
    )
    assert any(
        np.linalg.norm(corrupted.value - clean.value) > 1.0
        for clean, corrupted in zip(clean_gps, corrupted_gps)
    )


def test_robust_gating_rejects_outliers_and_improves_rmse() -> None:
    result = run_robust_fusion(
        robust_config=RobustFusionConfig(
            gps_dropout_probability=0.0,
            compass_dropout_probability=0.0,
            gps_outlier_every=3,
            gps_outlier_m=(5.0, -4.0),
            delay_every=0,
            gate_threshold=9.21,
        )
    )

    assert result.rejected_measurements.get("gps", 0) > 0
    assert result.position_rmse_m < result.ungated_position_rmse_m
    assert result.position_rmse_m < result.dead_reckoning_position_rmse_m


def test_missing_and_delayed_measurements_keep_estimator_finite() -> None:
    result = run_robust_fusion(
        scenario="circle",
        robust_config=RobustFusionConfig(
            gps_dropout_probability=0.35,
            compass_dropout_probability=0.25,
            gps_outlier_every=4,
            delay_every=2,
            delay_s=0.7,
            max_delay_s=0.1,
        ),
    )

    assert np.all(np.isfinite(result.estimates))
    assert np.all(np.isfinite(result.covariances))
    assert result.rejected_measurements.get("gps", 0) > 0
    assert 0.0 <= result.consistency_within_2sigma_fraction <= 1.0


def test_invalid_robust_config_is_rejected() -> None:
    with pytest.raises(ValueError, match="gate_threshold"):
        run_robust_fusion(robust_config=RobustFusionConfig(gate_threshold=0.0))

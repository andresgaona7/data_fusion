# Week 11: Robust Fusion and Real Data

## Goals

- [x] Log residuals, innovation covariance, and normalized innovation squared.
- [x] Reject unreasonable GPS and compass updates with innovation gating.
- [x] Handle missing, delayed, and corrupted measurements.
- [x] Compare the robust EKF with ungated EKF, dead reckoning, and a NumPy
      reference baseline.
- [x] Explain estimator consistency separately from estimator accuracy.

## Core Ideas

Week 10 assumed every GPS and compass measurement was reasonable. Week 11 adds
the checks a real robot needs before trusting a measurement.

The EKF computes an innovation:

```text
innovation = measurement - predicted_measurement
```

and its expected covariance:

```text
S = H P H^T + R
```

The normalized innovation squared, or NIS, is:

```text
NIS = innovation^T S^-1 innovation
```

A large NIS means the measurement is surprising relative to the filter's
reported uncertainty and that sensor's measurement covariance. If the NIS is
above a threshold, the update is rejected. This is not the same as saying the
measurement is impossible; it means the measurement is inconsistent with the
current estimator assumptions.

The lesson also simulates missing reports, delayed processing timestamps, and
corrupted GPS points. The CSV loader in `robust_fusion.py` can read a recorded
mobile-robot log with `timestamp_s`, `true_time_s`, `sensor_type`, value
columns, and `variance`, but the baseline exercise stays offline and
deterministic because no public dataset is checked into this repository.

## Before Running the Experiment

Write predictions before running any code:

1. Why should a corrupted GPS point create a large NIS?

   Answer: The residual becomes large compared with `S`, so the statistical
   distance between the predicted state and measurement increases.

2. What should happen if gating is disabled?

   Answer: The EKF will apply corrupted GPS updates and the trajectory should
   jump toward those bad measurements.

3. Why is consistency different from accuracy?

   Answer: Accuracy measures error against truth. Consistency asks whether the
   reported covariance honestly covers the typical error.

## Baseline Experiment

```bash
.venv/bin/python -m week_11.robust_fusion
```

The plot is saved to `week_11/artifacts/robust_fusion.png`.

Record:

- Measurements after dropout: 813
- Accepted updates: `{'compass': 34, 'gps': 11}`
- Rejected updates: `{'gps': 6}`
- Robust EKF position RMSE: 0.289 m
- Ungated EKF position RMSE: 0.661 m
- Dead-reckoning position RMSE: 0.483 m
- NumPy reference position RMSE: 1.310 m
- Maximum robust EKF position error: 0.614 m
- Final robust EKF position error: 0.532 m
- Position errors inside 2-sigma bound: 99.9%

Explain:

- Did robust gating improve over the ungated EKF?

  Yes. The robust EKF rejected six GPS updates and reduced position RMSE from
  0.661 m to 0.289 m.

- Which rejected measurements were outliers versus delayed measurements?

  In the baseline, rejected GPS updates include injected outliers and delayed
  GPS reports that arrived after the allowed delay window.

- Does the 2-sigma consistency fraction look plausible?

  It is conservative. A 99.9% in-bound fraction means the reported covariance
  is broad enough to cover nearly all position errors in this baseline.

## Controlled Experiments

Change one factor at a time.

### Disable Gating

```bash
.venv/bin/python -m week_11.robust_fusion \
  --disable-gating \
  --output week_11/artifacts/disable_gating.png
```

- Prediction:
- Observation: Robust EKF position RMSE matched the ungated RMSE at 0.661 m,
  maximum error increased to 1.131 m, and only 47.3% of position errors stayed
  inside the 2-sigma bound.
- Explanation: With gating disabled, corrupted GPS values are applied as if
  they were valid. Delayed measurements are still rejected because they do not
  match the current estimator time.

### Stronger GPS Outliers

```bash
.venv/bin/python -m week_11.robust_fusion \
  --gps-outlier-x 7.0 \
  --gps-outlier-y -6.0 \
  --output week_11/artifacts/strong_outliers.png
```

- Prediction:
- Observation: Robust EKF position RMSE stayed at 0.289 m, while ungated EKF
  position RMSE increased to 1.060 m and the NumPy reference baseline increased
  to 1.799 m.
- Explanation: The stronger corrupted GPS points produce larger innovations,
  so the gate rejects them before they can update the EKF state.

### More Dropout and Delay

```bash
.venv/bin/python -m week_11.robust_fusion \
  --dropout-probability 0.35 \
  --delay-every 2 \
  --delay-s 0.70 \
  --max-delay 0.10 \
  --output week_11/artifacts/dropout_delay.png
```

- Prediction:
- Observation: The estimator processed 13 GPS reports after dropout, accepted
  6 GPS updates, rejected 7 GPS updates, and reached 0.231 m position RMSE.
- Explanation: Missing data reduces the number of absolute position
  corrections, and delayed reports are rejected when their true measurement time
  is too far behind the filter's processing time.

## Explain What You Learned

1. When is rejecting a measurement justified?

   Answer: When its innovation is too large relative to the expected innovation
   covariance, or when it arrives too late for the current estimator state.

2. What are signs of an overconfident estimator?

   Answer: Small covariance, repeated large innovations, many gated updates,
   and errors that often fall outside the reported uncertainty bounds.

3. Why can rejecting too many measurements be harmful?

   Answer: The filter may stop receiving absolute corrections and drift like
   dead reckoning.

4. Why is simulated data easier than real recorded data?

   Answer: Simulation has known timing, calibration, covariance, and ground
   truth. Real logs often include missing fields, clock offsets, calibration
   errors, and sensor behavior that does not match simple Gaussian assumptions.

## Completion Checklist

- [x] I implemented innovation and residual logging.
- [x] I implemented statistical outlier rejection.
- [x] I handled missing and delayed measurements.
- [x] I added a loader path for recorded robot datasets.
- [x] I compared robust EKF, ungated EKF, dead reckoning, and a NumPy baseline.
- [x] I generated the baseline plot.
- [x] I changed one factor at a time.
- [x] I compared metrics against the baseline.
- [x] I answered the explanation questions in my own words.
- [x] I can explain when robust gating works and when it fails.

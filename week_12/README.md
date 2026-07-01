# Week 12: Final Sensor Fusion System

## Goals

- [x] Generate timestamped encoder, gyro, compass, and GPS measurements.
- [x] Process asynchronous sensors across multiple trajectory shapes.
- [x] Estimate robot position, derived velocity, and heading.
- [x] Reject unreasonable and delayed measurements.
- [x] Report RMSE, maximum error, residual statistics, and runtime.
- [x] Visualize ground truth, estimates, errors, and residual consistency.
- [x] Test core estimator behavior and capstone aggregation.

## Core Ideas

The final system combines the previous weeks into one end-to-end workflow. Week
8 generates timestamped measurements, Week 10 provides the EKF prediction and
update equations, and Week 11 adds residual logging, dropout, delay handling,
and innovation-based gating.

The EKF state is still `[x, y, heading]`. Week 12 reports velocity as a derived
quantity from consecutive pose estimates:

```text
velocity = change in estimated position / change in processing time
```

That makes the velocity report useful for evaluation without pretending the EKF
directly estimates velocity as a state variable.

The final plot compares three scenarios: mixed motion, straight motion, and
circular motion. For each scenario, the system reports position error against
ground truth and GPS normalized innovation squared (NIS). Large NIS values show
GPS updates that are inconsistent with the predicted state and covariance.

## Before Running the Experiment

Write predictions before running any code:

1. Which trajectory should be easiest to estimate?

   Answer: Straight motion should usually be easiest because heading changes
   are small and the motion model is less nonlinear.

2. What should happen to corrupted GPS reports?

   Answer: They should produce large GPS NIS values and be rejected before
   they can pull the EKF estimate away from the trajectory.

3. Why does runtime matter in a fusion system?

   Answer: A robot can only use the estimate if the pipeline processes sensor
   events faster than the real sensor stream arrives.

## Baseline Experiment

```bash
.venv/bin/python -m week_12.final_sensor_fusion_system
```

The plot is saved to `week_12/artifacts/final_sensor_fusion_system.png`.

Record:

- Scenarios: mixed, straight, circle
- Total measurements: 1756
- Encoder measurements: 823
- Gyro measurements: 823
- Compass measurements: 75
- GPS measurements: 35
- Accepted updates: `{'compass': 74, 'gps': 24}`
- Rejected updates: `{'gps': 11, 'compass': 1}`
- Average position RMSE: 0.263 m
- Average velocity RMSE: 0.096 m/s
- Average heading RMSE: 0.029 rad
- Worst position error: 0.618 m
- Total runtime: 0.058 s

Per-scenario metrics:

- mixed: position RMSE 0.289 m, velocity RMSE 0.084 m/s, heading RMSE 0.020
  rad, max GPS NIS 110.7
- straight: position RMSE 0.249 m, velocity RMSE 0.124 m/s, heading RMSE
  0.035 rad, max GPS NIS 136.5
- circle: position RMSE 0.252 m, velocity RMSE 0.081 m/s, heading RMSE 0.032
  rad, max GPS NIS 98.5

Explain:

- Did the final system handle multiple trajectories?

  Yes. The same robust EKF pipeline ran on mixed, straight, and circular
  trajectories and kept average position RMSE below 0.3 m.

- Did gating activate?

  Yes. The baseline rejected 11 GPS updates and one compass update. The large
  max GPS NIS values show the injected GPS failures were statistically far
  from the predicted measurements.

- Is velocity directly estimated?

  No. The EKF estimates pose. Velocity is derived from consecutive pose
  estimates so it can be evaluated and reported.

## Controlled Experiments

Change one factor at a time.

### Single Scenario

```bash
.venv/bin/python -m week_12.final_sensor_fusion_system \
  --scenario mixed \
  --output week_12/artifacts/mixed_only.png
```

- Prediction: Runtime should drop because only one trajectory is evaluated.
- Observation: The system processed only the mixed trajectory with 813 total
  measurements, reached 0.289 m position RMSE, 0.084 m/s velocity RMSE, 0.020
  rad heading RMSE, and finished in 0.035 s.
- Explanation: The estimator behavior matches the mixed scenario from the
  baseline, but the total runtime and measurement count are lower because the
  straight and circular trajectories are skipped.

### Disable Gating

```bash
.venv/bin/python -m week_12.final_sensor_fusion_system \
  --disable-gating \
  --output week_12/artifacts/disable_gating.png
```

- Prediction: Position RMSE and worst position error should increase because
  corrupted GPS updates are applied.
- Observation: Average position RMSE increased from 0.263 m to 0.481 m, and
  worst position error increased from 0.618 m to 1.131 m. The mixed scenario
  was hit hardest, with position RMSE increasing from 0.289 m to 0.661 m.
- Explanation: With innovation gating disabled, corrupted GPS measurements are
  accepted as long as they are not delayed. Those bad absolute updates pull the
  EKF state toward incorrect positions and increase trajectory error.

### More GPS Noise and Dropout

```bash
.venv/bin/python -m week_12.final_sensor_fusion_system \
  --gps-std 0.80 \
  --dropout-probability 0.35 \
  --output week_12/artifacts/noisy_dropout.png
```

- Prediction: Absolute corrections should be less frequent and less precise,
  so uncertainty and trajectory error should increase.
- Observation: GPS measurements dropped from 35 to 26, accepted GPS updates
  dropped from 24 to 18, average position RMSE increased from 0.263 m to 0.314
  m, and worst position error increased from 0.618 m to 0.735 m.
- Explanation: Higher GPS noise makes each absolute position update less
  informative, and dropout removes some corrections entirely. The estimator
  still remains stable because encoders, gyro, compass, and gating continue to
  constrain the state between GPS updates.

## Explain What You Learned

1. Why combine wheel encoders, gyroscope, compass, and GPS?

   Answer: Encoders and gyroscope provide frequent relative motion, while
   compass and GPS provide slower absolute corrections for heading and
   position.

2. What are the main assumptions?

   Answer: The wheel model is close to the robot's real motion, timestamps are
   meaningful, sensor covariance values are approximately correct, and outliers
   are rare enough that rejecting them does not remove too much useful data.

3. When should this estimator not be used?

   Answer: It should not be used without changes when the robot motion is not
   well described by differential-drive kinematics, the noise is strongly
   non-Gaussian, clocks are badly misaligned, or the environment creates long
   periods with no reliable absolute corrections.

## Completion Checklist

- [x] I generated or loaded timestamped sensor measurements.
- [x] I processed sensors operating at different rates.
- [x] I estimated position, derived velocity, and heading.
- [x] I rejected unreasonable measurements.
- [x] I handled temporary sensor dropout.
- [x] I reported RMSE, maximum error, residuals, and runtime.
- [x] I visualized ground truth, raw measurements, estimates, errors, and
      uncertainty-related residuals.
- [x] I included automated tests for estimator behavior.
- [x] I documented assumptions and tuning parameters.
- [x] I explained when the estimator works and when it should not be used.

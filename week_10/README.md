# Week 10: Multi-Sensor Extended Kalman Filter

## Goals

- [x] Fuse wheel odometry, gyroscope yaw rate, compass heading, and GPS position.
- [x] Process asynchronous measurements in timestamp order.
- [x] Compare multi-sensor EKF localization against encoder dead reckoning.
- [x] Test straight, circular, and mixed trajectories.
- [x] Diagnose poor initialization, bad covariance, and sensor-noise failures.

## Core Ideas

Week 9 used an EKF with commanded wheel speeds and GPS updates. Week 10 moves
closer to a real robot: the estimator receives timestamped sensor events. The
encoder and gyroscope events drive prediction. Compass and GPS events are
sequential correction steps.

The state is still:

```text
[x, y, heading]
```

The prediction model uses the latest forward velocity from wheel encoders and
the latest yaw rate from the gyroscope:

```text
x_next = x + forward_velocity dt cos(heading)
y_next = y + forward_velocity dt sin(heading)
heading_next = heading + yaw_rate dt
```

GPS directly measures global position:

```text
z_gps = [x, y] + noise
```

Compass directly measures heading:

```text
z_compass = heading + noise
```

Each correction is applied when that sensor event arrives. The filter does not
wait for all sensors to report at the same time.

## Before Running the Experiment

Write predictions before running any code:

1. Why should the EKF beat encoder-only dead reckoning?

   Encoder-only dead reckoning accumulates bias and noise. GPS gives absolute
   position corrections, and the compass gives absolute heading corrections.

2. Which sensors affect prediction in this implementation?

   Encoders provide forward velocity, and the gyroscope provides yaw rate.
   Their latest values are used to predict the next state between measurement
   timestamps.

3. Which sensors correct the EKF state directly?

   GPS corrects `x` and `y`; the compass corrects `heading`.

4. What should happen if the initial covariance is too small?

   The filter becomes overconfident in a bad initial estimate, so later
   measurements move the state too slowly and errors can stay large.

## Baseline Experiment

```bash
.venv/bin/python -m week_10.multi_sensor_ekf
```

The plot is saved to `week_10/artifacts/multi_sensor_ekf.png`.

Record:

- Encoder measurements: 381
- Gyro measurements: 381
- Compass measurements: 39
- GPS measurements: 20
- EKF position RMSE: 0.213 m
- Dead-reckoning position RMSE: 0.483 m
- Maximum EKF position error: 0.504 m
- Final EKF position error: 0.147 m
- Final EKF heading error: 0.001 rad

Explain:

- Did the EKF improve over dead reckoning?

  Yes. The baseline EKF reduced position RMSE from 0.483 m for encoder-only
  dead reckoning to 0.213 m because compass and GPS measurements repeatedly
  corrected drift.

- Why are GPS and compass updates processed separately?

  They arrive at different rates and timestamps. Sequential EKF updates let
  each sensor correct the state as soon as its measurement is available.

- Which plot behavior shows estimator consistency?

  The uncertainty grows during prediction intervals and drops after absolute
  GPS or compass corrections. That is the expected relationship between
  process uncertainty and measurement updates.

## Controlled Experiments

Change one factor at a time.

### Straight Trajectory

```bash
.venv/bin/python -m week_10.multi_sensor_ekf \
  --scenario straight \
  --output week_10/artifacts/straight.png
```

- Prediction: Straight motion should be easier than mixed turning because the
  heading changes less often.
- Observation: EKF position RMSE was 0.183 m and maximum position error was
  0.320 m.
- Explanation: The estimator still needs GPS and compass corrections, but the
  motion model has fewer nonlinear turning effects to linearize.

### Circular Trajectory

```bash
.venv/bin/python -m week_10.multi_sensor_ekf \
  --scenario circle \
  --output week_10/artifacts/circle.png
```

- Prediction: Circular motion should stress heading and yaw-rate errors more
  than straight motion.
- Observation: EKF position RMSE was 0.209 m and maximum position error was
  0.510 m.
- Explanation: Continuous turning makes heading errors affect both `x` and
  `y`, so compass and gyro tuning matter more.

### Poor Initialization

```bash
.venv/bin/python -m week_10.multi_sensor_ekf \
  --initial-x-error 2.0 \
  --initial-y-error -1.5 \
  --initial-heading-error 1.2 \
  --initial-position-std 0.05 \
  --initial-heading-std 0.03 \
  --output week_10/artifacts/poor_initialization.png
```

- Prediction: The EKF should recover slowly because the covariance says the
  bad initial state is very certain.
- Observation: EKF position RMSE increased to 1.799 m and maximum position
  error increased to 2.500 m.
- Explanation: A small initial covariance reduces the Kalman gain, so GPS and
  compass measurements cannot correct the bad starting state quickly.

### Noisy GPS

```bash
.venv/bin/python -m week_10.multi_sensor_ekf \
  --gps-std 1.20 \
  --output week_10/artifacts/noisy_gps.png
```

- Prediction: GPS corrections should receive less trust and position RMSE
  should increase.
- Observation: EKF position RMSE increased to 0.369 m and maximum position
  error increased to 0.602 m.
- Explanation: Larger GPS covariance increases `R`, lowering the GPS update's
  influence on the state.

## Explain What You Learned

1. Why does a multi-sensor EKF process measurements sequentially?

   Real sensors do not usually share one timestamp or update rate. Sequential
   updates let the estimator predict to each event time and then apply the
   matching observation model.

2. Why can a compass correction improve future position estimates?

   Heading controls the direction of future motion. A better heading estimate
   makes the next predicted `x` and `y` changes point in the correct global
   direction.

3. Why is estimator consistency different from accuracy?

   Accuracy is closeness to truth. Consistency asks whether the filter's
   covariance honestly represents its expected error. An estimator can have a
   low error briefly while still being overconfident.

4. Name three common EKF divergence causes from this lesson.

   Poor initialization, overconfident initial covariance, and underestimated
   measurement noise can all make the EKF trust the wrong information too much.

5. Why does sensor rate matter?

   Higher-rate prediction sensors limit drift between absolute corrections,
   while slower GPS or compass updates allow more time for process uncertainty
   and bias-driven error to grow.

## Completion Checklist

- [x] I implemented the multi-sensor EKF.
- [x] I generated the baseline plot.
- [x] I generated every controlled experiment plot.
- [x] I changed one factor at a time.
- [x] I compared metrics against the baseline.
- [x] I tested multiple trajectories.
- [x] I diagnosed at least three introduced failures.
- [x] I answered the explanation questions in my own words.
- [x] I can explain when the method works and when it fails.

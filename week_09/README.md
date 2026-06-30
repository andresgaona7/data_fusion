# Week 9: Extended Kalman Filter Foundations

## Goals

- Understand why nonlinear robot motion needs local linearization.
- Compute analytical Jacobians and compare them with numerical finite differences.
- Implement the EKF prediction step for a `[x, y, heading]` state.
- Add GPS position updates with a linear observation model.
- Plot the estimate, GPS measurements, position error, heading error, and state uncertainty.
- Identify when linearization can become inaccurate.

## Core Ideas

### Why EKF?

The standard Kalman filter assumes that prediction and measurement models are
linear. A 2D robot does not move linearly in global coordinates because heading
appears inside sine and cosine terms:

```text
x_next = x + v dt cos(heading)
y_next = y + v dt sin(heading)
heading_next = heading + yaw_rate dt
```

The Extended Kalman Filter keeps the nonlinear motion model for the state
prediction, but it uses a local linear approximation to propagate covariance.

### Jacobian

A Jacobian is a matrix of partial derivatives. For this week's motion model,
the prediction Jacobian `F = df/dx` describes how a small error in the current
state changes the next predicted state:

```text
F =
[1, 0, -v dt sin(heading)]
[0, 1,  v dt cos(heading)]
[0, 0,  1]
```

This is the linearization step. It is local because it is only accurate near
the current estimate.

### Prediction and Update

The EKF prediction uses the nonlinear motion model:

```text
x_prior = f(x_previous, control)
P_prior = F P_previous F.T + Q
```

The GPS update is linear because GPS directly measures global position:

```text
z = [x, y] + noise
H =
[1, 0, 0]
[0, 1, 0]
```

GPS does not directly measure heading. It can still indirectly improve future
heading behavior because heading affects the next nonlinear motion prediction.

## Before Running the Experiment

Write your predictions:

1. Why does heading appear in the position prediction?

   Heading defines which global direction the robot moves. The same forward
   speed changes `x` and `y` differently depending on `cos(heading)` and
   `sin(heading)`.

2. Which matrix is the local linear approximation of the motion model?

   The motion Jacobian `F = df/dx`. It approximates how small errors in
   `[x, y, heading]` affect the next predicted state.

3. Does GPS directly correct heading in this simplified Week 9 update?

   No. GPS directly measures only global `x` and `y`, so the observation
   matrix `H` has no heading column contribution.

4. What should happen to covariance during prediction?

   Covariance should usually grow. The prediction propagates the old
   uncertainty through the Jacobian and adds process noise with
   `P_prior = F P_previous F.T + Q`.

5. What should happen to position covariance after a GPS update?

   Position covariance should decrease because the filter receives an absolute
   position measurement and becomes more certain about `x` and `y`.

## Baseline Experiment

```bash
.venv/bin/python -m week_09.ekf_foundations
```

The plot is saved to `week_09/artifacts/ekf_foundations.png`.

Record:

- GPS measurements: 17
- Position RMSE: 0.246 m
- Maximum position error: 0.525 m
- Final position error: 0.036 m
- Final heading error: 0.024 rad
- Maximum Jacobian check error: 3.043e-10

Explain:

- Did the EKF estimate stay closer to ground truth than the noisy GPS points alone?

  Yes. At the GPS timestamps, the noisy GPS points have about 0.400 m RMSE,
  while the EKF estimate has about 0.231 m RMSE. The EKF is closer because it
  combines the motion prediction with GPS corrections instead of following
  every noisy GPS point exactly.

- Where does uncertainty grow between GPS updates?

  Uncertainty grows during prediction, before the next GPS correction arrives.
  The position and heading covariance both increase through
  `P_prior = F P_previous F.T + Q`, with the position growth easiest to see in
  the plot.

- Why is the Jacobian check useful before trusting the EKF?

  The EKF uses the Jacobian to propagate covariance. If the analytical
  Jacobian is wrong, the filter can become overconfident, underconfident, or
  apply GPS corrections with the wrong trust. Comparing it with a numerical
  finite-difference Jacobian catches derivative mistakes early.

## Controlled Experiments

Change one factor at a time.

### Noisier GPS

```bash
.venv/bin/python -m week_09.ekf_foundations \
  --gps-std 0.80 \
  --output week_09/artifacts/noisy_gps.png
```

- Prediction: The GPS points should scatter farther from ground truth. The EKF
  should trust each GPS update less, so position RMSE should increase and the
  estimate should rely more on the motion model between updates.
- Observation: Position RMSE increased to 0.361 m and maximum position error
  increased to 0.706 m.
- Explanation: Larger measurement noise increases `R`, so each GPS correction
  receives less trust and the estimate depends more on the motion prediction.

### More Process Noise

```bash
.venv/bin/python -m week_09.ekf_foundations \
  --process-std 0.08 \
  --heading-process-std 0.04 \
  --output week_09/artifacts/high_process_noise.png
```

- Prediction: The uncertainty plot should grow faster between GPS updates. The
  EKF should be more willing to move toward each GPS measurement because the
  prediction is treated as less certain.
- Observation: Position RMSE increased to 0.318 m and maximum position error
  increased to 0.712 m.
- Explanation: Larger process noise increases `Q`, so uncertainty grows faster
  during prediction and the filter becomes more willing to move toward GPS
  measurements.

### Slower GPS

```bash
.venv/bin/python -m week_09.ekf_foundations \
  --gps-rate 0.5 \
  --output week_09/artifacts/slow_gps.png
```

- Prediction: There should be fewer absolute position corrections. Error and
  uncertainty should have more time to grow between GPS updates, especially near
  turns.
- Observation: GPS measurements dropped from 17 to 9, position RMSE increased
  to 0.320 m, and final position error increased to 0.226 m.
- Explanation: Slower GPS gives the prediction more time to drift between
  absolute corrections.

## Explain What You Learned

1. Where does linearization occur in this EKF?

   Linearization occurs during the prediction stage when the motion Jacobian
   `F = df/dx` is computed around the current state estimate. The nonlinear
   motion model predicts the next state, and `F` propagates the covariance.

2. Why is a correct Jacobian essential?

   The EKF uses the Jacobian to propagate covariance. If the analytical
   Jacobian is wrong, the filter can become overconfident, underconfident, or
   apply GPS corrections with the wrong trust.

3. Why can linearization be inaccurate for a bad initial estimate or a large time step?

   Linearization is only a local approximation. If the estimate is far from the
   true state, or if a large time step makes the robot rotate or move a lot
   before the next update, the local straight-line approximation can describe
   the wrong part of the nonlinear motion curve.

4. Why does GPS update only `x` and `y` directly in this lesson?

   The simulated GPS measurement is only global position: `[x, y]`. Its
   observation matrix is therefore
   `[1, 0, 0]` and `[0, 1, 0]`, so it directly observes position but not
   heading.

5. How are `Q`, `R`, and `P` different?

   `Q` is process-noise covariance: how much uncertainty the motion prediction
   adds. `R` is measurement-noise covariance: how noisy the GPS measurement is.
   `P` is the filter's current state covariance: how uncertain the EKF is about
   its own `[x, y, heading]` estimate.

## Completion Checklist

- [x] I implemented the nonlinear motion model.
- [x] I implemented the analytical motion Jacobian.
- [x] I compared the analytical Jacobian with numerical finite differences.
- [x] I implemented the EKF prediction step.
- [x] I implemented GPS position updates.
- [x] I generated the baseline plot.
- [x] I generated every controlled experiment plot.
- [x] I changed one factor at a time.
- [x] I compared metrics against the baseline.
- [x] I answered the explanation questions in my own words.
- [x] I can explain when local linearization works and when it fails.

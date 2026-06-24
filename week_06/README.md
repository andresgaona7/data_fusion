# Week 6: Matrix Kalman Filter

## Goals

- Represent position and velocity in one state vector.
- Implement a matrix Kalman filter with NumPy.
- Use state-transition, observation, process-noise, measurement-noise, and
  covariance matrices.
- Fuse velocity odometry with GPS-like absolute position measurements.
- Compare fused estimation against velocity-only dead reckoning.
- Test GPS dropout, GPS outliers, process-noise tuning, and measurement-noise
  tuning.

## Core Ideas

### State Vector

This week estimates two state variables together:

```text
x = [position, velocity]
```

Position and velocity are coupled: if velocity is uncertain, future position
becomes uncertain too.

### Prediction Model

The constant-velocity model is:

```text
position[k] = position[k-1] + velocity[k-1] * dt
velocity[k] = velocity[k-1]
```

Matrix form:

```text
x_prior = F * x_previous
P_prior = F * P_previous * F.T + Q

F = [[1, dt],
     [0,  1]]
```

`Q` represents uncertainty from unmodeled acceleration.

### Observation Models

Velocity odometry measures velocity:

```text
z_velocity = H_velocity * x
H_velocity = [0, 1]
```

GPS-like position measures position:

```text
z_position = H_position * x
H_position = [1, 0]
```

The same state can be updated by different sensors at different times.

### Matrix Correction

For each measurement:

```text
y = z - H * x_prior
S = H * P_prior * H.T + R
K = P_prior * H.T * inverse(S)
x_posterior = x_prior + K * y
P_posterior = (I - K * H) * P_prior
```

The innovation `y` is the measurement surprise. The Kalman gain `K` decides how
each state variable should respond to that measurement.

## Before Running the Experiment

Write your predictions:

1. Which state variables are estimated?
   
   Position and velocity:

   ```text
   x = [position, velocity]
   ```

2. Which sensor directly measures position?

   The GPS-like absolute position sensor.

3. Which sensor directly measures velocity?

   The odometry-like velocity sensor.

4. Why can a position measurement affect the velocity estimate?

   Because the covariance matrix can contain position-velocity correlation.
   When a position measurement reduces position error, the Kalman gain can also
   update velocity if the filter believes position and velocity errors are
   related.

5. What should happen during GPS dropout?

   During GPS dropout, the filter cannot use absolute position corrections. It
   keeps predicting with the constant-velocity model and correcting with
   velocity measurements, so position uncertainty and drift should grow until
   GPS updates return.

6. What should happen when a GPS outlier is inserted?

   A GPS outlier should create a large position innovation. This simple filter
   does not reject outliers, so the outlier can pull the position estimate in
   the wrong direction. Later we will add gating or rejection logic.

7. What does higher process noise do?

   Higher process noise increases `Q`, so the prediction is considered less
   certain. The filter usually becomes more responsive to measurements, but it
   may also let more measurement noise affect the estimate.

## Baseline Experiment

```bash
.venv/bin/python -m week_06.matrix_kalman
```

The plot is saved to `week_06/artifacts/matrix_kalman.png`.

Record:

- Process acceleration std: 0.450 m/s^2
- Position measurement variance: 1.4400
- Velocity measurement variance: 0.0324
- GPS updates used: 36
- GPS outliers inserted: 0
- Dead-reckoning position RMSE: 0.978 m
- Matrix KF position RMSE: 0.313 m
- Matrix KF velocity RMSE: 0.100 m/s
- Final position error: 0.401 m
- Final velocity error: -0.086 m/s

Explain:

- Did the matrix Kalman filter improve over velocity-only dead reckoning?

  Yes. Dead-reckoning position RMSE is `0.978 m`, while matrix Kalman position
  RMSE is `0.313 m`. The filter stays closer to the true position because GPS
  updates correct the accumulated velocity-integration drift.

- Where do GPS position updates pull the estimate back?

  At GPS update times, visible as green GPS points and small bends or jumps in
  the blue Kalman estimate. In the error plot, these updates pull the blue error
  curve back toward zero after it drifts.

- Why can GPS position measurements influence velocity?

  Because the state covariance `P` can contain position-velocity correlation.
  If the filter believes position and velocity errors are related, then a
  position innovation produces a Kalman gain with both position and velocity
  components. This is different from the measurement covariance `R`, which
  describes sensor noise.

- What does the innovation plot reveal?

  It shows measurement surprise: `innovation = measurement - predicted
  measurement`. Velocity innovations stay near zero when odometry agrees with
  the predicted velocity. GPS position innovations show when absolute position
  corrections disagree with the predicted position; large spikes can indicate
  noise, outliers, dropout recovery, or poor tuning.

## Controlled Experiments

### GPS Dropout

```bash
.venv/bin/python -m week_06.matrix_kalman \
  --gps-dropout-start 10 --gps-dropout-end 20 \
  --output week_06/artifacts/gps_dropout.png
```

- Prediction: With GPS missing from 10 s to 20 s, the filter should rely on
  prediction and velocity updates during that interval. Position uncertainty and
  drift should grow more than in the baseline until GPS updates return.
- Observation: GPS updates decrease from `36` to `25`. Matrix KF position RMSE
  increases from `0.313 m` to `0.338 m`, while final position error stays
  similar: `0.401 m` baseline versus `0.409 m` with dropout.
- Explanation: The filter does not become completely blind during GPS dropout
  because it still receives velocity measurements. Those velocity updates help
  constrain the state, but without absolute position updates the position error
  can drift during the gap. When GPS returns, position innovations pull the
  estimate back toward the absolute reference.

### GPS Outlier

```bash
.venv/bin/python -m week_06.matrix_kalman \
  --gps-outlier-time 18 --gps-outlier 8 \
  --output week_06/artifacts/gps_outlier.png
```

- Prediction: The outlier should create a large GPS position innovation and
  pull the position estimate in the wrong direction. Because this simple filter
  has no outlier rejection, performance should get worse.
- Observation: GPS outliers inserted increases from `0` to `1`. Matrix KF
  position RMSE increases from `0.313 m` to `0.463 m`, and final position error
  increases from `0.401 m` to `0.612 m`.
- Explanation: The outlier is treated as a valid GPS measurement, so the
  correction step moves the state toward a bad position. Later measurements and
  velocity updates pull the estimate back, but the outlier creates a transient
  error that increases RMSE and can affect the final error.

### Higher Process Noise

```bash
.venv/bin/python -m week_06.matrix_kalman \
  --process-std 1.2 \
  --output week_06/artifacts/high_process_noise.png
```

- Prediction: Higher process noise should increase the Kalman gain because the
  prediction is considered less certain. The estimate should respond more to
  measurements.
- Observation: Matrix KF position RMSE stays almost the same, changing from
  `0.313 m` to `0.312 m`. Velocity RMSE increases from `0.100 m/s` to
  `0.116 m/s`. Final position error changes from `0.401 m` to `0.393 m`, and
  final velocity error improves from `-0.086 m/s` to `-0.020 m/s`.
- Explanation: Higher process noise makes the filter trust the motion model
  less and the measurements more. In this run, position accuracy is nearly
  unchanged, but velocity becomes noisier overall. The final velocity error is
  better at the last sample, but the full-trajectory velocity RMSE is worse.

### Overtrust GPS

```bash
.venv/bin/python -m week_06.matrix_kalman \
  --position-variance 0.09 \
  --output week_06/artifacts/overtrust_gps.png
```

- Prediction: Reducing position measurement variance should make the filter
  trust GPS more. Position may respond more strongly to GPS updates, but it can
  also inherit more GPS noise. Velocity may change too because position and
  velocity are coupled through the covariance matrix.
- Observation: Matrix KF position RMSE increases from `0.313 m` to `0.377 m`,
  and velocity RMSE increases slightly from `0.100 m/s` to `0.102 m/s`. Final
  position error improves from `0.401 m` to `0.190 m`, while final velocity
  error changes from `-0.086 m/s` to `-0.108 m/s`.
- Explanation: Overtrusting GPS makes each GPS update pull the state more
  strongly. In this run, the final position happens to improve, but the
  full-trajectory position RMSE gets worse because the filter follows noisy GPS
  measurements too aggressively. Velocity changes slightly because position
  updates can influence velocity through state covariance.

### Undertrust Velocity

```bash
.venv/bin/python -m week_06.matrix_kalman \
  --velocity-variance 1.0 \
  --output week_06/artifacts/undertrust_velocity.png
```

- Prediction: Increasing velocity measurement variance should make the filter
  trust odometry less. Velocity tracking should get worse, and position may
  also get worse because position prediction depends on velocity.
- Observation: Velocity measurement variance increases from `0.0324` to
  `1.0000`. Matrix KF position RMSE increases from `0.313 m` to `0.466 m`, and
  velocity RMSE increases from `0.100 m/s` to `0.260 m/s`. Final position error
  improves from `0.401 m` to `0.314 m`, but final velocity error worsens from
  `-0.086 m/s` to `-0.208 m/s`.
- Explanation: Undertrusting velocity makes the filter rely less on frequent
  odometry updates. GPS still corrects position once per second, but velocity is
  less directly constrained, so velocity error increases and position tracking
  is worse over the full trajectory. The final position error is better only at
  the last sample; RMSE shows the full-run behavior.

## Explain What You Learned

1. What does the state vector contain?

   The state vector contains position and velocity:

   ```text
   x = [position, velocity]
   ```

2. What does the transition matrix `F` do?

   The transition matrix predicts how the state changes over one time step. For
   the constant-velocity model, it uses `dt` to update position from velocity:

   ```text
   position[k] = position[k-1] + velocity[k-1] * dt
   velocity[k] = velocity[k-1]
   ```

3. What does the covariance matrix `P` represent?

   `P` is the state-estimate covariance. It represents the filter's uncertainty
   about position, velocity, and their correlation. 

4. What does the process-noise matrix `Q` represent?

   `Q` is process noise. It represents uncertainty added during prediction
   because the motion model is imperfect, such as unmodeled acceleration.

5. What does an observation matrix `H` do?

   `H` maps the state vector into the sensor's measurement space. For example,
   `H = [1, 0]` selects position from `[position, velocity]`, while
   `H = [0, 1]` selects velocity.

6. Why can a position update change the velocity estimate?

   Because position and velocity can be correlated in the state covariance
   matrix `P`. If the filter believes their errors are related, a position
   innovation can produce a Kalman gain that updates both position and velocity.

7. What happens during GPS dropout?

   During GPS dropout, the filter keeps predicting and updating with velocity
   measurements, but it loses absolute position corrections. Position error can
   drift during the gap. When GPS returns, position updates pull the estimate
   back toward the absolute reference.

8. Why do outliers create large innovations?

   Innovation is the difference between the measurement and the predicted
   measurement. An outlier is far from the predicted value, so it creates a
   large innovation. In this simple filter, that large innovation still gets
   applied unless outlier rejection is added.

9. What does observability mean here?

   Observability means whether the available measurements contain enough
   information to infer the state variables. Here, velocity is directly observed
   by odometry, position is directly observed by GPS when available, and the
   motion model links position and velocity over time.

10. How is this different from the scalar Kalman filter?

    The scalar filter estimated one value with scalar equations. The matrix
   filter estimates multiple coupled state variables using vectors and matrices.
   It can use different observation matrices for different sensors and can let
   one measurement update multiple state variables through covariance coupling.

## Completion Checklist

- [x] I can represent position and velocity in one state vector.
- [x] I implemented matrix prediction and correction with NumPy.
- [x] I used different observation matrices for velocity and position sensors.
- [x] I compared matrix Kalman filtering against velocity-only dead reckoning.
- [x] I tested GPS dropout, outliers, process-noise tuning, and
      measurement-noise tuning.
- [x] I wrote numerical tests for prediction and correction steps.
- [x] I can explain observability at an intuitive level.

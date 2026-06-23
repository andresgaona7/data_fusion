# Week 4: Uncertainty Propagation and Complementary Filtering

## Goals

- Understand covariance as uncertainty and correlation.
- Propagate uncertainty through a simple `[position, velocity]` motion model.
- Combine fast relative measurements with slow absolute measurements.
- Implement a complementary filter.
- Simulate different sensor update rates.
- Test timestamp offsets and calibration bias.

## Core Ideas

### Covariance

Variance describes uncertainty in one variable. Covariance describes how two
variables vary together. For a one-dimensional state:

```text
state = [position, velocity]
```

the covariance matrix is:

```text
P = [[position_variance, position_velocity_covariance],
     [position_velocity_covariance, velocity_variance]]
```

The diagonal values describe uncertainty in each state variable. The off-
diagonal value describes correlation: if velocity is uncertain, future position
becomes uncertain in a related way.

### Uncertainty Propagation

For a constant-velocity prediction:

```text
position[k] = position[k-1] + velocity[k-1] * dt
velocity[k] = velocity[k-1]
```

the covariance prediction is:

```text
P[k] = F * P[k-1] * F.T + Q
```

where `F` is the motion-model matrix and `Q` is process noise. `Q` represents
uncertainty added because the model is imperfect, such as unmodeled
acceleration.

### Fast Relative and Slow Absolute Sensors

A relative sensor, such as velocity or odometry, can update quickly but drift
because small errors accumulate. An absolute sensor, such as GPS or landmark
position, updates more slowly but can correct accumulated drift.

This week uses:

- Fast velocity measurements at 20 Hz.
- Slow absolute position measurements at 1 Hz.
- A velocity bias to create dead-reckoning drift.

### Complementary Filter

The fast sensor predicts position:

```text
predicted_position = previous_estimate + measured_velocity * dt
```

When an absolute measurement arrives, the complementary filter blends them:

```text
estimate = alpha * predicted_position
         + (1 - alpha) * absolute_position
```

- Large `alpha`: trust fast relative prediction more.
- Small `alpha`: trust slow absolute measurement more.

The best value depends on sensor noise, drift, update rate, latency, and
calibration.

### Timing and Calibration

Fusion assumes measurements refer to the same physical time and coordinate
frame. A timestamp offset applies an absolute measurement at the wrong time. A
calibration bias shifts an absolute sensor by a systematic amount. Both can
make fusion worse even if the filter equation is implemented correctly.

## Before Running the Experiment

Write your predictions:

1. Why should uncertainty grow during prediction without correction?

   During prediction, the filter uses a motion model without an absolute
   correction. The model is imperfect, so process noise is added at every step.
   Position also depends on velocity, so velocity uncertainty is transferred
   into position uncertainty over time.

2. Why does velocity dead reckoning drift?

   Velocity dead reckoning integrates velocity over time. Any velocity bias or
   persistent velocity error becomes accumulated position error. Random velocity
   noise can also create a wandering position estimate.

3. What should happen when slow absolute measurements are blended into the
   estimate?

   The drift should be reduced, not necessarily disappear. The absolute
   measurements pull the estimate back toward an external position reference,
   but they also contain noise and may arrive slowly.

4. What happens when `alpha` is close to 1?

   The filter trusts the fast relative prediction more, so the estimate should
   be smoother between absolute updates but keep more dead-reckoning drift.

5. What happens when `alpha` is close to 0?

   The filter trusts the slow absolute measurement more, so drift should be
   corrected more aggressively but measurement noise can enter the estimate
   more strongly.

6. Why can a timestamp offset or calibration bias make fusion worse?

   A timestamp offset applies a measurement to the wrong point in the motion.
   Calibration bias shifts the absolute sensor by a systematic amount. Both
   make the correction point toward the wrong value.

## Baseline Experiment

```bash
.venv/bin/python -m week_04.complementary_filter
```

The plot is saved to `week_04/artifacts/complementary_filter.png`.

Record:

- Alpha: 0.85
- Absolute updates used: 25
- Dead-reckoning RMSE: 0.417 m
- Complementary-filter RMSE: 0.208 m
- Final dead-reckoning position error: 0.800 m
- Final complementary-filter position error: 0.276 m
- Final propagated position standard deviation: 3.645 m
- Final propagated velocity standard deviation: 0.221 m/s

Explain:

- How much did the absolute corrections reduce drift?

  RMSE decreases from `0.417 m` to `0.208 m`, which is about a 50% reduction.
  Final position error decreases from `0.800 m` to `0.276 m`, about a 65%
  reduction.

- Where does the complementary estimate move toward the absolute sensor?

  It moves toward the absolute sensor at the update times, once per second in
  the baseline. In the error plot this appears as small jumps or bends in the
  red curve where absolute measurements are applied.

- Why does the propagated uncertainty grow even when the plotted estimate is
  corrected?

  The plotted uncertainty is the open-loop propagated covariance from the
  prediction model. It shows how uncertainty would grow without modeling
  correction updates. The complementary filter correction improves the estimate,
  but this simple covariance plot is not reduced at each absolute update.

## Controlled Experiments

Change one factor at a time.

### Trust Relative Motion More

```bash
.venv/bin/python -m week_04.complementary_filter \
  --alpha 0.97 \
  --output week_04/artifacts/high_alpha.png
```

- Prediction: The estimate should follow velocity dead reckoning more and keep
  more drift.
- Observation: Complementary-filter RMSE increases from `0.208 m` to
  `0.349 m`; final complementary error increases from `0.276 m` to `0.616 m`.
- Explanation: With `alpha=0.97`, 97% of each correction comes from the
  predicted relative-motion estimate and only 3% comes from the absolute
  position measurement.

### Trust Absolute Position More

```bash
.venv/bin/python -m week_04.complementary_filter \
  --alpha 0.35 \
  --output week_04/artifacts/low_alpha.png
```

- Prediction: The estimate should follow the absolute measurements more and
  correct drift more strongly, but it may become noisier at update times.
- Observation: Complementary-filter RMSE is `0.279 m`; final complementary
  error decreases to `0.128 m`, but the error curve has stronger jumps around
  absolute updates.
- Explanation: With `alpha=0.35`, 65% of each correction comes from the slow
  absolute position measurement. This reduces drift but injects more absolute
  sensor noise.

### Slower Absolute Sensor

```bash
.venv/bin/python -m week_04.complementary_filter \
  --absolute-rate 0.25 \
  --output week_04/artifacts/slow_absolute_sensor.png
```

- Prediction: Drift should grow for longer between corrections because absolute
  updates arrive less often.
- Observation: Absolute updates decrease from `25` to `7`. Complementary-filter
  RMSE increases to `0.334 m`, and final complementary error increases to
  `0.576 m`.
- Explanation: The relative velocity estimate drifts between absolute
  corrections. With fewer corrections, the filter has fewer opportunities to
  pull the estimate back toward the external reference.

### Timestamp Offset

```bash
.venv/bin/python -m week_04.complementary_filter \
  --timestamp-offset 0.5 \
  --output week_04/artifacts/timestamp_offset.png
```

- Prediction: Absolute corrections should be applied at the wrong time, so they
  can pull the estimate in the wrong direction.
- Observation: Complementary-filter RMSE increases to `0.259 m`, and final
  complementary error changes sign to `-0.249 m`.
- Explanation: The behavior is deterministic, not undefined. The filter treats
  delayed or early absolute measurements as if they belong to the nearest fast
  timestamp, so corrections are made using stale or premature position data.

### Calibration Bias

```bash
.venv/bin/python -m week_04.complementary_filter \
  --absolute-bias 1.0 \
  --output week_04/artifacts/calibration_bias.png
```

- Prediction: A positive absolute-position bias should pull the fused estimate
  above the true position.
- Observation: Dead-reckoning RMSE increases to `1.345 m` because the initial
  absolute position is biased. Complementary-filter RMSE increases to
  `1.167 m`, and final complementary error becomes `1.276 m`.
- Explanation: Calibration bias is a systematic value error, not a timing
  error. Every absolute correction points toward a position that is about
  `1.0 m` too high, so the bias does not disappear by repeated updates.

## Explain What You Learned

1. What does covariance represent?

   Covariance represents uncertainty in multiple state variables and how their
   errors vary together. The diagonal terms are variances; the off-diagonal
   terms are correlations between state errors.

2. Why does covariance grow during prediction?

   It grows because each prediction step adds process noise and carries
   previous uncertainty forward. In the constant-velocity model, velocity
   uncertainty also becomes position uncertainty because position is predicted
   using velocity.

3. What does the position-velocity covariance term mean?

   It means position and velocity errors are related. If velocity is uncertain,
   future position becomes uncertain in a correlated way because position is
   calculated from velocity over time.

4. Why is a fast relative sensor useful?

   It provides frequent motion information, so the estimate can respond quickly
   between slower absolute corrections. Its weakness is drift.

5. Why is a slow absolute sensor useful?

   It can correct accumulated drift because it observes position relative to an
   external reference instead of only integrating motion.

6. What does `alpha` control in the complementary filter?

   It controls the blend between the predicted relative-motion estimate and the
   absolute position correction. Larger `alpha` trusts relative motion more;
   smaller `alpha` trusts the absolute sensor more.

7. Why can latency or timestamp offsets damage fusion?

   They make measurements refer to the wrong physical time. If the robot is
   moving, a correct position measurement from the wrong time is still the wrong
   correction for the current state.

8. Why does calibration bias not disappear by averaging?

   Because calibration bias is systematic. Averaging repeated measurements with
   the same offset still leaves the same offset.

9. What is the difference between uncertainty growth and actual estimation
   error?

   Uncertainty growth is the filter's predicted confidence or spread before
   comparing to ground truth. Actual estimation error is the difference between
   the estimate and the true value. A filter can be uncertain but accurate, or
   confident but wrong.

## Completion Checklist

- ☑️ I can explain covariance and correlation.
- ☑️ I propagated uncertainty through a simple motion model.
- ☑️ I implemented and tested a complementary filter.
- ☑️ I combined fast relative measurements with slow absolute corrections.
- ☑️ I tested different sensor update rates.
- ☑️ I tested timestamp offset and calibration bias.
- ☑️ I can explain how the complementary-filter weight changes behavior.
- ☑️ I answered the nine explanation questions in my own words.

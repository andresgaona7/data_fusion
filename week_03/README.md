# Week 3: State Estimation and Motion Models

## Goals

- Define state, measurement, control input, motion model, and observation model.
- Represent one-dimensional robot state as position and velocity.
- Estimate position by integrating velocity.
- Estimate velocity and position by integrating acceleration.
- Compare constant-position and constant-velocity models.
- Understand why dead reckoning accumulates error.

## Core Ideas

### State and Measurements

The **state** contains the variables needed to describe the system. For this
lesson:

```text
state = [position, velocity]
```

The state is not necessarily measured directly:

- A velocity sensor directly measures velocity.
- An accelerometer directly measures acceleration.
- Position can be inferred by integrating velocity.
- Velocity and position can be inferred by integrating acceleration.

A **measurement** is a sensor observation. An **estimate** is the calculated
belief about the state.

### Motion and Observation Models

A **motion model** predicts how the state changes:

```text
new position = old position + velocity * dt
new velocity = old velocity + acceleration * dt
```

When acceleration is assumed constant during one time step:

```text
new position = old position
             + old velocity * dt
             + 0.5 * acceleration * dt^2
```

An **observation model** describes how a state produces an expected sensor
measurement. For a direct velocity sensor:

```text
expected velocity measurement = state velocity
```

Acceleration can be treated as a control input to the motion model in this
lesson because it drives the state from one time step to the next.

### Dead Reckoning

Dead reckoning estimates the current state by starting from a known state and
integrating relative motion measurements.

Velocity integration:

```text
position[k] = position[k-1]
            + 0.5 * (measured_velocity[k-1] + measured_velocity[k]) * dt
```

This is the trapezoidal rule: it approximates the velocity between two samples
using their average. It is more accurate than assuming the previous velocity
remains constant for the entire interval.

Acceleration integration:

```text
position[k] = position[k-1]
            + velocity[k-1] * dt
            + 0.5 * measured_acceleration[k-1] * dt^2

velocity[k] = velocity[k-1] + measured_acceleration[k-1] * dt
```

No absolute position measurement corrects these estimates. Each integration
step carries previous errors forward, so even a small bias can create large
position drift. Acceleration-derived position is particularly sensitive
because acceleration is integrated twice.

### Simple Motion Models

- **Constant-position model:** predicts that position will not change.
- **Constant-velocity model:** predicts that velocity remains unchanged during
  the next time step.

The constant-velocity model usually predicts a moving robot better, but it is
still imperfect when the robot accelerates. A model contributes information
about how the state should evolve between measurements; it does not guarantee
that the prediction is correct.

## Before Running the Experiment

Write your predictions:

1. Which variables are directly measured, and which are inferred?

   Velocity and acceleration are directly measured by their respective
   simulated sensors. Position is inferred by integration. A second velocity
   estimate is also inferred by integrating acceleration.

2. Which position estimate should drift faster: integration of velocity or
   double integration of acceleration? Why?

   Double integration of acceleration should drift faster because acceleration
   errors first accumulate into velocity error and that velocity error is then
   integrated into position error.

3. What shape should position error have when velocity has a constant positive
   bias?

   It should increase linearly. A constant velocity bias `b_v` creates
   approximately `b_v * time` position error.

4. What shape should position error have when acceleration has a constant
   positive bias?

   It should increase quadratically. A constant acceleration bias `b_a`
   creates approximately `0.5 * b_a * time^2` position error.

5. When should a constant-velocity model outperform a constant-position model?

   When the robot is moving with nearly constant velocity. If the robot is
   stationary, both models can perform similarly; if it accelerates, the
   constant-velocity assumption becomes less accurate.

## Baseline Experiment

```bash
.venv/bin/python -m week_03.state_estimation
```

The plot is saved to `week_03/artifacts/state_estimation.png`.

Record:

- Position-from-velocity RMSE: 0.279
- Position-from-acceleration RMSE: 1.635
- Constant-position model RMSE: 0.143
- Constant-velocity model RMSE: 0.002
- Final velocity-integration position error: 0.505 m
- Final acceleration-integration position error: 3.577 m

Explain:

- Which dead-reckoning estimate accumulates error faster?

  The position estimate obtained from acceleration accumulates error faster.
  Acceleration error is integrated once into velocity and again into position,
  so its effect compounds over time.

- Where does the constant-velocity model become less accurate?

  When there is acceleration or deceleration

- Why does position continue to be wrong after a temporary measurement error?

  Integration adds each measured increment to the previous estimate. A
  temporary velocity error adds an incorrect amount of distance; when later
  measurements become correct, they add correct increments to a position that
  already contains that offset. Without an absolute position measurement,
  nothing removes the accumulated error.

## Controlled Experiments

Change one factor at a time.

### No Sensor Error

```bash
.venv/bin/python -m week_03.state_estimation \
  --velocity-noise-std 0 --velocity-bias 0 \
  --acceleration-noise-std 0 --acceleration-bias 0 \
  --output week_03/artifacts/no_sensor_error.png
```

- Prediction: Both integration estimates should reproduce the ground truth
  because the sensors contain no noise or bias.
- Observation: Both position RMSE values and final position errors are
  effectively `0.000 m`.
- Explanation: With exact initial conditions, exact sensor values, and a motion
  profile compatible with the integration equations, no sensor error
  accumulates. This is an ideal simulation result, not a realistic expectation
  for physical sensors.

### Velocity Bias Only

```bash
.venv/bin/python -m week_03.state_estimation \
  --velocity-noise-std 0 --velocity-bias 0.15 \
  --acceleration-noise-std 0 --acceleration-bias 0 \
  --output week_03/artifacts/velocity_bias.png
```

- Prediction: A constant velocity bias should produce position error that
  increases linearly.
- Final position error: 3 m
- Explanation of the error shape: The error follows
  `position_error = velocity_bias * time`. A `0.15 m/s` bias over 20 seconds
  therefore produces `3 m` of position error.

### Acceleration Bias Only

```bash
.venv/bin/python -m week_03.state_estimation \
  --velocity-noise-std 0 --velocity-bias 0 \
  --acceleration-noise-std 0 --acceleration-bias 0.05 \
  --output week_03/artifacts/acceleration_bias.png
```

- Prediction: Acceleration bias should produce linearly growing velocity error
  and quadratically growing position error.
- Final position error: 10 m
- Explanation of the error shape: For constant acceleration bias,
  `position_error = 0.5 * acceleration_bias * time^2`. With `0.05 m/s^2` over
  20 seconds, the result is `0.5 * 0.05 * 20^2 = 10 m`.

### Random Noise Without Bias

```bash
.venv/bin/python -m week_03.state_estimation \
  --velocity-noise-std 0.15 --velocity-bias 0 \
  --acceleration-noise-std 0.08 --acceleration-bias 0 \
  --output week_03/artifacts/random_noise.png
```

- Prediction: Both estimates should wander away from the ground truth.
  Acceleration integration should generally be more sensitive because it
  integrates noise twice.
- Observation: Position-from-velocity RMSE is `0.146 m`, while
  position-from-acceleration RMSE is `0.578 m`. Their final errors are
  `-0.177 m` and `1.154 m`, respectively.
- Why does integrated random noise not simply disappear? Individual positive
  and negative errors may partly cancel, but integration forms a running sum.
  At any finite time the accumulated sum is usually not exactly zero. Each
  realization therefore produces a random walk-like error; double integration
  makes the acceleration-derived position wander more strongly.

### Lower Sampling Rate

```bash
.venv/bin/python -m week_03.state_estimation \
  --sample-rate 2 \
  --output week_03/artifacts/lower_sample_rate.png
```

- Prediction: A larger `dt` should make one-step motion-model errors larger and
  make rapid changes less well represented.
- Observation: The constant-position model RMSE increases from `0.143 m` to
  `0.716 m`, and the constant-velocity model RMSE increases from `0.002 m` to
  `0.039 m`. In this particular seeded run, acceleration-derived position RMSE
  decreases from `1.635 m` to `1.024 m`.
- How does a larger `dt` affect numerical integration and model assumptions?
  Each update spans more time, so the assumption that acceleration or velocity
  remains constant during the interval is less accurate. The lower
  acceleration RMSE here does not prove that a lower sampling rate is better:
  this simplified simulation assigns the same noise standard deviation to each
  sample, so reducing the rate also reduces the number of random errors being
  accumulated. Real sensor noise must be modeled with its sampling and
  bandwidth characteristics when comparing rates.

## Explain What You Learned

1. What is the state in this experiment?

   [position, velocity] 

2. What is measured directly and what is inferred?

   Velocity and acceleration are measured directly. Position is inferred from
   velocity, while a second velocity estimate and a second position estimate
   are inferred from acceleration.

3. What does the motion model contribute?

   The motion model predicts how position and velocity should change between
   measurements. It supplies a physically meaningful estimate during the time
   between observations and can infer an unmeasured state variable from known
   motion. Later filters will combine this prediction with sensor corrections.
   Its benefit depends on how well its assumptions match the real motion.

4. What is the observation model for the velocity sensor?

   The observation model maps the state `[position, velocity]` to the expected
   velocity measurement:

   ```text
   expected_measurement = state velocity
   ```

   Integrating acceleration creates an alternative velocity estimate; it is
   not the velocity sensor's observation model.

5. Why does velocity dead reckoning drift?

   Each position update is added to the previous estimate. Noise causes the
   estimate to wander, and velocity bias creates linearly growing position
   error. Without an absolute position correction, accumulated error remains.

6. Why is position from acceleration usually more sensitive to bias?

   Acceleration bias is integrated into linearly growing velocity error, then
   integrated again into quadratically growing position error.

7. When is the constant-velocity model inaccurate?

   When the robot accelerates or decelerates, because the model assumes
   velocity stays constant during the prediction interval. Its error also grows
   when the interval `dt` becomes larger.

8. What kind of measurement could correct accumulated position drift?

   An absolute position measurement such as GPS, a camera or lidar landmark,
   motion capture, or another external positioning system.

## Completion Checklist

- ☑️ I can distinguish state, measurement, control input, and estimate.
- ☑️ I can explain a motion model and an observation model.
- ☑️ I integrated velocity to estimate position.
- ☑️ I integrated acceleration to estimate velocity and position.
- ☑️ I compared constant-position and constant-velocity models.
- ☑️ I tested noise, velocity bias, acceleration bias, and sampling rate.
- ☑️ I can explain why dead reckoning accumulates error.
- ☑️ I answered the eight explanation questions in my own words.

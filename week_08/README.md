# Week 8: Two-Dimensional Sensor Simulation

## Goals

- Simulate wheel encoders, gyroscope, compass, and GPS measurements.
- Give each sensor its own noise, bias, covariance, and update rate.
- Build a timestamp-ordered measurement stream.
- Compare ground truth, raw measurements, and encoder-only dead reckoning.
- Test deterministic behavior with a fixed random seed.
- Study how timestamp jitter and bias can break later fusion steps.

## Core Ideas

### Measurement Stream

Each sensor reading is stored as a measurement with:

```text
timestamp_s
true_time_s
sensor_type
value
covariance
```

The timestamp is the time an estimator would process. The true time is the
simulation time that produced the reading. In a perfect simulator these can be
the same, but real systems can have latency or timestamp jitter.

### Sensor Models

This week simulates four common mobile-robot sensors:

- **Wheel encoders:** measure left and right wheel speed.
- **Gyroscope:** measures yaw rate.
- **Compass:** measures heading.
- **GPS:** measures global `x, y` position.

Each model uses the same basic pattern:

```text
measurement = true_value + bias + random_noise
```

Bias is dangerous because averaging more samples does not remove it. Random
noise makes individual readings jump around, but bias pulls all readings in the
same wrong direction.

### Asynchronous Sensors

Sensors do not all update at the same rate. In the baseline experiment:

- Encoders run at 20 Hz.
- Gyro runs at 20 Hz.
- Compass runs at 2 Hz.
- GPS runs at 1 Hz.

The output stream is sorted by timestamp so a future estimator can process
measurements in time order.

### Dead Reckoning Baseline

Encoder-only dead reckoning integrates the measured wheel speeds through the
differential-drive motion model:

```text
forward_velocity = (right + left) / 2
yaw_rate = (right - left) / wheel_base
```

This is useful as a baseline. It can be smooth, but it drifts when encoder
noise or bias accumulates.

## Before Running the Experiment

Write your predictions:

1. Which sensors update most often?

   Encoders and gyro should update most often because they run at 20 Hz.

2. Which sensor directly measures global position?

   GPS directly measures global `x, y` position.

3. Which sensors directly measure heading or turning?

   The compass directly measures heading, and the gyro directly measures yaw
   rate.

4. Why can encoder-only dead reckoning drift?

   Dead reckoning integrates wheel-speed measurements over time, so small noise
   and bias accumulate into position and heading error.

5. Why is a timestamp-ordered stream useful?

   A fusion system must process measurements in the order they become available.
   Sorting by timestamp prepares the same event-driven structure needed by later
   Kalman and EKF lessons.

## Baseline Experiment

```bash
.venv/bin/python -m week_08.sensor_simulation
```

The plot is saved to `week_08/artifacts/sensor_simulation.png`.

Record:

- Scenario: mixed
- Measurements: 821
- Encoder measurements: 381
- Gyro measurements: 381
- Compass measurements: 39
- GPS measurements: 20
- Dead-reckoning position RMSE: 0.061 m
- Maximum position error: 0.096 m
- Timestamp jitter std: 0.000 s
- Latency: 0.000 s

Explain:

- Why are there many more encoder and gyro samples than GPS samples?

  Encoders and gyro run at 20 Hz, while GPS runs at 1 Hz. High-rate relative
  sensors provide frequent motion information, and slow absolute sensors provide
  occasional corrections.

- Why is GPS noisy but still valuable?

  GPS points are scattered, but they observe global position directly. Encoder
  dead reckoning is smoother, but it can drift because it integrates biased
  wheel-speed measurements.

- What does the dead-reckoning error show?

  The error grows when wheel-speed bias and noise accumulate. This demonstrates
  why later fusion should combine smooth relative motion with absolute
  corrections.

## Controlled Experiments

### Straight Line

```bash
.venv/bin/python -m week_08.sensor_simulation \
  --scenario straight \
  --output week_08/artifacts/straight.png
```

- Prediction: The ground-truth path should be straight, while biased encoder
  dead reckoning slowly separates from it.
- Observation: The path is straight, but encoder-only dead reckoning drifts
  because both wheel speeds include noise and bias. This run produced 434
  measurements, with 0.103 m dead-reckoning RMSE and 0.189 m maximum position
  error.
- Explanation: Equal wheel speeds create straight motion in the true model.
  Equal bias on both wheels mainly changes the integrated distance, while
  independent wheel noise can also create small heading errors. The estimated
  endpoint therefore does not exactly match ground truth.

### Circular Motion

```bash
.venv/bin/python -m week_08.sensor_simulation \
  --scenario circle \
  --output week_08/artifacts/circle.png
```

- Prediction: The robot should follow a curved path, and heading should wrap
  near the `-pi` and `pi` boundary.
- Observation: The path curves, compass readings follow the wrapped heading,
  and GPS points scatter around the true path. This run produced 520
  measurements, with 0.035 m dead-reckoning RMSE and 0.058 m maximum position
  error.
- Explanation: Different left and right wheel speeds create yaw rate. Compass
  and gyro observe orientation differently: compass measures heading, while gyro
  measures turn rate.

### Larger Encoder Bias

```bash
.venv/bin/python -m week_08.sensor_simulation \
  --encoder-bias 0.08 \
  --output week_08/artifacts/large_encoder_bias.png
```

- Prediction: Dead-reckoning position error should increase.
- Observation: The encoder-only path moves farther away from ground truth.
  Dead-reckoning RMSE increased from 0.061 m in the baseline to 0.298 m, and
  maximum position error increased from 0.096 m to 0.437 m.
- Explanation: Bias is systematic, so integrating biased wheel speeds creates a
  persistent position error.

### Timestamp Jitter

```bash
.venv/bin/python -m week_08.sensor_simulation \
  --timestamp-jitter 0.03 \
  --latency 0.05 \
  --output week_08/artifacts/timestamp_jitter.png
```

- Prediction: The measurement stream will still be sorted, but the processing
  timestamp can differ from the true measurement time.
- Observation: Counts and sensor values remain deterministic for the same seed,
  but timestamps include jitter and latency. The dead-reckoning RMSE remains
  0.061 m here because this baseline integrates encoder measurements by
  `true_time_s`, not by the delayed processing timestamp.
- Explanation: Timestamp errors are dangerous for fusion because a correct
  measurement can be applied at the wrong estimator time when future filters
  process the timestamp-ordered stream.

## Explain What You Learned

1. What does a sensor model describe?

   It describes how the sensor converts the true robot state or command into a
   noisy, biased measurement.

2. Why do measurements include covariance?

   Covariance records the expected measurement uncertainty. Later fusion
   algorithms use it to decide how much trust to give each sensor.

3. Why are encoders and gyro called relative sensors?

   They measure motion or change. They are useful at high rate, but their errors
   accumulate when integrated.

4. Why are GPS and compass called absolute sensors?

   They measure position or direction in a global reference. They may be slower
   or noisier, but they can correct accumulated drift.

5. What is the difference between latency and timestamp jitter?

   Latency is a consistent delay. Timestamp jitter is random variation around
   the expected measurement time.

6. Why is this week needed before EKF work?

   EKF localization needs realistic event-driven measurements. This simulator
   creates the asynchronous sensor stream that later filters will consume.

## Completion Checklist

- [x] I simulated encoder, gyro, compass, and GPS measurements.
- [x] I gave each sensor independent noise, bias, rate, and covariance.
- [x] I created a timestamp-ordered measurement stream.
- [x] I compared ground truth, GPS, and encoder-only dead reckoning.
- [x] I tested deterministic results with a fixed random seed.
- [x] I can explain how bias, update rate, and timestamp errors affect fusion.

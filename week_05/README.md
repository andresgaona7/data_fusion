# Week 5: Scalar Kalman Filter

## Goals

- Implement a scalar Kalman filter from scratch.
- Understand prediction, innovation, correction, and Kalman gain.
- Relate Kalman gain to process uncertainty `Q` and measurement uncertainty
  `R`.
- Understand the role of estimate uncertainty `P`.
- Plot prior estimate, measurement, posterior estimate, gain, innovation, and
  variance.
- Test how changing `Q`, `R`, and initial `P` changes behavior.

## Core Ideas

### Scalar State

This lesson estimates one scalar value:

```text
state = position
```

The model is a random walk:

```text
predicted_position = previous_position
```

This model is intentionally simple. It says, "before seeing the next
measurement, assume the state stays where it was, but allow uncertainty to grow
by `Q`."

### Prediction

```text
x_prior = x_posterior_previous
P_prior = P_posterior_previous + Q
```

- `x` is the estimated scalar state.
- `P` is uncertainty in the estimate.
- `Q` is process variance, representing uncertainty added by the model.

Increasing `Q` means the filter believes the state may change more between
measurements.

### Innovation

```text
innovation = measurement - x_prior
innovation_variance = P_prior + R
```

The innovation is the measurement surprise. If it is large, the measurement and
prediction disagree.

`R` is measurement variance. Increasing `R` means the filter believes the
measurement is noisier.

### Correction

```text
kalman_gain = P_prior / (P_prior + R)
x_posterior = x_prior + kalman_gain * innovation
P_posterior = (1 - kalman_gain) * P_prior
```

The Kalman gain decides how strongly to move toward the measurement:

- High gain: trust the measurement more.
- Low gain: trust the prediction more.

The posterior estimate becomes the starting point for the next prediction.

## Before Running the Experiment

Write your predictions:

1. What should happen to the Kalman gain when `R` increases?

   The Kalman gain should decrease. A larger `R` means the filter believes the
   measurement is noisier, so it trusts the measurement less and the prediction
   more.

2. What should happen to the Kalman gain when `Q` increases?

   The Kalman gain should increase. A larger `Q` means the filter believes the
   model prediction is less certain, so it adapts more strongly to new
   measurements.

3. What should happen when initial `P` is very large?

   The first Kalman gains should be large because the filter starts with low
   confidence in its initial estimate. It should move quickly toward early
   measurements, then the gain should settle as `P` becomes smaller.

4. Why does the posterior variance usually become smaller than the prior
   variance after an update?

   The update uses measurement information to reduce uncertainty. Mathematically
   `P_posterior = (1 - K) * P_prior`, so when the Kalman gain `K` is between 0
   and 1, posterior variance is smaller than prior variance.

5. Why is the innovation useful for diagnosing the filter?

   Because it represents the error between the measurement and the prediction.

6. How is this different from a low-pass filter?

   A low-pass filter uses a fixed smoothing rule. A Kalman filter explicitly
   tracks uncertainty with `P`, uses model uncertainty `Q` and measurement
   uncertainty `R`, computes a gain from those uncertainties, and produces both
   an estimate and an uncertainty.

## Baseline Experiment

```bash
.venv/bin/python -m week_05.scalar_kalman
```

The plot is saved to `week_05/artifacts/scalar_kalman.png`.

Record:

- Q process variance: 0.0400
- R measurement variance: 0.7225
- Initial P variance: 4.0000
- Measurement RMSE: 0.822 m
- Prior estimate RMSE: 0.594 m
- Posterior estimate RMSE: 0.509 m
- Mean Kalman gain: 0.217
- Final Kalman gain: 0.209
- Final posterior variance: 0.1512

Explain:

- Did the Kalman filter improve over raw measurements?

  Yes. Measurement RMSE is `0.822 m`, while posterior estimate RMSE is
  `0.509 m`, so the Kalman estimate is closer to the true position than the raw
  measurements in this run.

- Where does the posterior estimate lag behind fast changes?

  The posterior lags most when the true position changes direction or rises
  quickly, especially around the sharp rise near 16-18 seconds and the decline
  after about 24 seconds. The random-walk model predicts "stay near the previous
  value", so the estimate needs measurements to pull it toward fast changes.

- How does the Kalman gain change after the first few measurements?

  It starts high because the initial variance `P=4.0` says the first estimate
  is uncertain. After a few measurements, posterior variance drops, so the gain
  settles near `0.209`.

- What does a large innovation mean?

  A large innovation means the current measurement is far from the prior
  prediction, not from the mean of all measurements. It can indicate a real
  state change, an outlier, bad tuning, or a poor motion model.

## Controlled Experiments

Change one factor at a time.

### Higher Process Variance

```bash
.venv/bin/python -m week_05.scalar_kalman \
  --process-variance 0.40 \
  --output week_05/artifacts/high_q.png
```

- Prediction: The Kalman gain should increase because larger `Q` means the
  model prediction is less certain. The filter should adapt faster to
  measurements.
- Observation: Mean Kalman gain increases from `0.217` to `0.520`, and final
  gain increases from `0.209` to `0.517`. Posterior RMSE changes from
  `0.509 m` to `0.501 m`, and final posterior variance increases from `0.1512`
  to `0.3736`.
- Explanation: Higher process variance adds more uncertainty during prediction.
  Since the prior is less trusted, the correction step gives more weight to the
  measurement. This can reduce lag, but it also lets more measurement noise
  enter the estimate.

### Lower Process Variance

```bash
.venv/bin/python -m week_05.scalar_kalman \
  --process-variance 0.002 \
  --output week_05/artifacts/low_q.png
```

- Prediction: The Kalman gain should decrease because smaller `Q` means the
  model prediction is considered more reliable. The filter should adapt more
  slowly to measurements.
- Observation: Mean Kalman gain decreases from `0.217` to `0.068`, and final
  gain decreases from `0.209` to `0.051`. Posterior RMSE increases from
  `0.509 m` to `1.033 m`, and final posterior variance decreases from `0.1512`
  to `0.0370`.
- Explanation: Lower process variance adds little uncertainty during
  prediction, so the filter becomes overconfident in the random-walk model. It
  trusts measurements too little, causing strong lag when the true position
  changes.

### Higher Measurement Variance

```bash
.venv/bin/python -m week_05.scalar_kalman \
  --measurement-variance 4.0 \
  --output week_05/artifacts/high_r.png
```

- Prediction: The Kalman gain should decrease because larger `R` means the
  measurement is considered noisier. The estimate should become smoother but
  lag more.
- Observation: Mean Kalman gain decreases from `0.217` to `0.104`, and final
  gain decreases from `0.209` to `0.095`. Posterior RMSE increases from
  `0.509 m` to `0.787 m`, and final posterior variance increases from `0.1512`
  to `0.3805`.
- Explanation: Higher measurement variance makes the filter trust each
  measurement less. The estimate is less affected by noisy measurements, but it
  also responds more slowly to real changes in the state.

### Lower Measurement Variance

```bash
.venv/bin/python -m week_05.scalar_kalman \
  --measurement-variance 0.09 \
  --output week_05/artifacts/low_r.png
```

- Prediction: The Kalman gain should increase because smaller `R` means the
  measurement is considered more reliable. The estimate should follow
  measurements more closely, with less lag but more sensitivity to measurement
  noise.
- Observation: Mean Kalman gain increases from `0.217` to `0.485`, and final
  gain increases from `0.209` to `0.481`. Posterior RMSE decreases from
  `0.509 m` to `0.486 m`, and final posterior variance decreases from `0.1512`
  to `0.0432`.
- Explanation: Lower measurement variance makes the correction step move more
  strongly toward each measurement. This can improve tracking when measurements
  are actually reliable, but if `R` is underestimated the filter may chase
  measurement noise.

### Large Initial Uncertainty

```bash
.venv/bin/python -m week_05.scalar_kalman \
  --initial-estimate 8.0 --initial-variance 25.0 \
  --output week_05/artifacts/high_initial_p.png
```

- Prediction: The first Kalman gains should be large because the filter starts
  with low confidence in its initial estimate. It should move quickly toward
  early measurements, then the gain should settle as `P` becomes smaller.
- Observation: The first gain is about `0.972`, so the estimate jumps quickly
  from the bad initial estimate `8.0 m` toward the first measurement. Mean gain
  is `0.219`, final gain is `0.209`, and final posterior variance is `0.1512`,
  which are nearly the same as the baseline after the transient. Posterior RMSE
  is `0.506 m`, close to the baseline `0.509 m`.
- Explanation: A large initial `P` mainly affects the early updates. The filter
  initially trusts measurements strongly because it knows the initial estimate
  is uncertain. After several corrections, `P` shrinks and the gain converges
  back to the same steady behavior set by `Q` and `R`.

## Explain What You Learned

1. What does the prediction step do?

   It creates the prior estimate before seeing the current measurement. In this
   scalar random-walk filter, the predicted state stays equal to the previous
   posterior estimate, while the prior uncertainty increases by `Q`.

2. What does the innovation represent?

   It is the difference between the current measurement and the prior
   prediction:

   ```text
   innovation = measurement - prior
   ```

   It tells us how surprising the measurement is compared with what the filter
   expected.

3. What does the correction step do?

   It uses the innovation and Kalman gain to move the prior estimate toward the
   measurement. It also reduces uncertainty from prior variance to posterior
   variance.

4. What does the Kalman gain control?

   It controls how much the correction moves toward the measurement. High gain
   trusts the measurement more; low gain trusts the prediction more.

5. What does `Q` represent physically?

   `Q` is process variance: uncertainty added by the motion or process model.
   Physically, it represents how much the true state might change in ways the
   model does not explicitly predict.

6. What does `R` represent physically?

   `R` is measurement variance: uncertainty in the sensor reading. Larger `R`
   means the filter believes the measurements are noisier.

7. What does `P` represent physically?

   `P` is estimate variance: the filter's uncertainty about its current state
   estimate. `P_prior` is before correction; `P_posterior` is after correction.

8. Why does increasing `R` make the filter trust measurements less?

   `R` appears in the denominator of the Kalman gain:

   ```text
   K = P_prior / (P_prior + R)
   ```

   Larger `R` makes the denominator larger, so `K` becomes smaller and the
   correction moves less toward the measurement.

9. Why does increasing `Q` make the filter adapt faster?

   Larger `Q` increases `P_prior`, meaning the prediction is less certain. That
   raises the Kalman gain, so the filter corrects more strongly toward new
   measurements and adapts faster.

10. Why is a Kalman filter more than a low-pass filter?

    A low-pass filter usually uses a fixed smoothing weight. A Kalman filter
   computes its gain from uncertainty: prior uncertainty `P`, process
   uncertainty `Q`, and measurement uncertainty `R`. It also exposes innovation
   and posterior variance, which help diagnose whether the model and
   measurements agree.


## Completion Checklist

- ✅ I can explain prediction, innovation, correction, and Kalman gain.
- ✅ I implemented a scalar Kalman filter from scratch.
- ✅ I plotted prior estimate, measurement, posterior estimate, and
      uncertainty.
- ✅ I changed `Q`, `R`, and initial `P` independently.
- ✅ I verified that noisier measurements receive less trust.
- ✅ I can explain every scalar equation in plain language.
- ✅ I can predict the effect of increasing `Q` or `R`.
- ✅ I can explain why a Kalman filter is more than a low-pass filter.

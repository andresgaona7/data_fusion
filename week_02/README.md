# Week 2: Basic Filtering and Weighted Fusion

## Goals

- Understand Gaussian noise and measurement variance.
- Implement a causal moving-average filter.
- Implement an exponential low-pass filter.
- Fuse two independent measurements using their variances.
- Distinguish smoothing one sensor from fusing multiple sensors.
- Observe the tradeoff between noise reduction and response delay.

## Core Ideas

### Gaussian Measurement Noise

A simplified sensor model is:

```text
measurement = true value + random noise
```

For zero-mean Gaussian noise:

- The **mean** describes the center of the error distribution.
- The **standard deviation** describes its typical spread.
- The **variance** is the standard deviation squared.

A lower variance means the sensor is expected to be more precise. This does not
prove that every individual reading is better.

### Smoothing

A moving average and an exponential low-pass filter use current and previous
measurements from the **same sensor**. They reduce rapid fluctuations, but they
can delay real changes in the signal.

Moving average over the latest `N` measurements:

```text
filtered[k] = mean(measurement[k-N+1 : k+1])
```

Exponential low-pass filter:

```text
filtered[k] = alpha * measurement[k]
            + (1 - alpha) * filtered[k-1]
```

A smaller `alpha` produces more smoothing and usually more delay.

### Variance-Weighted Fusion

Fusion combines information from **different sensors**. For two independent,
unbiased sensors, use inverse variance as information:

```text
information_a = 1 / variance_a
information_b = 1 / variance_b

weight_a = information_a / (information_a + information_b)
weight_b = information_b / (information_a + information_b)

fused = weight_a * measurement_a + weight_b * measurement_b
```

The lower-variance sensor receives more weight. The method assumes the
uncertainties are meaningful and the sensor errors are unbiased and
independent.

## Before Running the Experiment

Write your predictions:

1. Which sensor should receive more fusion weight: `0.4 m` standard deviation
   or `1.2 m` standard deviation?
   
   The sensor with a `0.4 m` standard deviation should receive more weight
   because its measurements have lower variance.

2. What happens to a moving average when its window becomes larger?
   
   The output should contain less rapid noise, but it should respond more slowly
   to real changes. A moving average can reduce the effect of a short spike, but
   it is not a robust outlier-rejection method.

3. What happens to an exponential filter when `alpha` becomes smaller?

   It should produce a smoother signal with more delay because each new
   measurement contributes less to the output.

4. Is smoothing one sensor the same as fusing two sensors? Why?

   No. Smoothing uses measurements over time from one sensor to reduce rapid
   variation. Fusion combines information from multiple sensors, normally using
   their uncertainty to determine how much each sensor should contribute.

5. What happens if a noisy sensor claims unrealistically low uncertainty?

   The fusion algorithm will assign it too much weight, allowing its noisy
   measurements to dominate the estimate.

## Baseline Experiment

```bash
.venv/bin/python -m week_02.filtering_and_fusion
```

The plot is saved to `week_02/artifacts/filtering_and_fusion.png`.

Record:

- Sensor A weight: 0.900 
- Sensor B weight: 0.100
- Sensor A RMSE: 0.379 m
- Sensor B RMSE: 1.241 m
- Moving-average RMSE: 0.363 m
- Exponential-filter RMSE: 0.344 m
- Weighted-fusion RMSE: 0.376 m

Explain:

- Which result had the lowest RMSE?

  In this configuration, the exponential filter has the lowest RMSE:
  `0.344 m`.

- Where do the smoothed signals lag behind the ground truth?

  The smoothed signals lag near rapid changes and turning points, including
  around 1, 5-7, 10-11, 15-16, and 18 seconds. The delay is not limited to one
  timestamp.

- Why does Sensor A receive more weight?

  Sensor A has a standard deviation of `0.4 m`, so its variance is `0.16 m^2`.
  Sensor B has a standard deviation of `1.2 m`, so its variance is `1.44 m^2`.
  Inverse-variance weighting therefore assigns Sensor A 90% of the weight.

## Controlled Experiments

Change one factor at a time.

### Larger Moving-Average Window

```bash
.venv/bin/python -m week_02.filtering_and_fusion \
  --window-size 21 \
  --output week_02/artifacts/large_window.png
```

- Prediction: The larger window should produce a smoother output with more
  delay.
- Observation: The moving-average RMSE increases from `0.363 m` to `0.876 m`.
  The signal is smoother, but it lags substantially around changes in direction.
- Noise-versus-delay explanation: A larger window averages more previous
  measurements, reducing rapid variation but retaining old information for
  longer. In this changing trajectory, the delay error is greater than the
  noise reduction benefit.

### Smaller Exponential Alpha

```bash
.venv/bin/python -m week_02.filtering_and_fusion \
  --alpha 0.08 \
  --output week_02/artifacts/small_alpha.png
```

- Prediction: A smaller `alpha` should produce a smoother output with more
  delay.
- Observation: The exponential-filter RMSE increases from `0.344 m` to
  `0.832 m`, with visible lag around rapid changes.
- Noise-versus-delay explanation: With `alpha=0.08`, only 8% of each new
  measurement enters the output. Previous filtered values dominate, reducing
  rapid noise but slowing the response to real motion.

### Equal Declared Uncertainty

The sensors still have actual standard deviations of `0.4 m` and `1.2 m`, but
the fusion algorithm is told that both are `0.8 m`.

```bash
.venv/bin/python -m week_02.filtering_and_fusion \
  --estimated-a-std 0.8 --estimated-b-std 0.8 \
  --output week_02/artifacts/equal_uncertainty.png
```

- Prediction: Both sensors should receive equal weight even though Sensor B is
  actually noisier.
- Observed weights: Sensor A = `0.500`; Sensor B = `0.500`.
- Weighted-fusion RMSE: `0.670 m`, compared with `0.376 m` using the correct
  uncertainty.
- Explanation: The algorithm is incorrectly told that the sensors are equally
  precise, so it gives too much weight to noisy Sensor B. The ground truth does
  not have an RMSE; RMSE measures an estimate relative to ground truth.

### Underestimate the Noisy Sensor

The noisy Sensor B actually has a `1.2 m` standard deviation, but the algorithm
is told it has only `0.2 m`.

```bash
.venv/bin/python -m week_02.filtering_and_fusion \
  --estimated-a-std 0.4 --estimated-b-std 0.2 \
  --output week_02/artifacts/underestimated_noisy_sensor.png
```

- Prediction: Sensor B should receive too much weight, causing the fused result
  to become noisier.
- Observed weights: Sensor A = `0.200`; Sensor B = `0.800`.
- Weighted-fusion RMSE: `1.005 m`.
- Explanation: Underestimating Sensor B's uncertainty does not change its
  actual noise. It makes the algorithm trust that existing noise too much,
  moving the fused estimate toward Sensor B.

### Overestimate the Accurate Sensor

Sensor A actually has a `0.4 m` standard deviation, but the algorithm is told
it has `2.0 m`.

```bash
.venv/bin/python -m week_02.filtering_and_fusion \
  --estimated-a-std 2.0 --estimated-b-std 1.2 \
  --output week_02/artifacts/overestimated_accurate_sensor.png
```

- Prediction: Sensor A should receive too little weight, so the fusion should
  become less accurate by relying more on noisy Sensor B.
- Observed weights: Sensor A = `0.265`; Sensor B = `0.735`.
- Weighted-fusion RMSE: `0.930 m`.
- Explanation: Overestimating Sensor A's uncertainty makes the algorithm
  distrust the more precise sensor. Sensor B then dominates the estimate even
  though its actual measurements are noisier.

## Explain What You Learned

1. Why is variance used to represent measurement uncertainty?
   
   Variance measures the spread of measurement errors around their mean, so it
   represents precision or random uncertainty. Variance alone does not measure
   accuracy: a sensor can have low variance and still be inaccurate because of
   bias.

2. Why does inverse-variance weighting trust the lower-variance sensor more?

   Under the assumptions that both sensors are unbiased and correctly modeled,
   lower variance means measurements are more concentrated around the true
   value. Inverse variance treats that sensor as providing more information.

3. Why can smoothing reduce noise but introduce delay?

   Smoothing combines the current measurement with previous measurements or
   filtered values. This reduces rapid random changes, but old information
   remains in the output and slows its response to real changes.

4. What is the conceptual difference between filtering and fusion?

   Filtering or smoothing can process one sensor over time. Fusion combines
   information from multiple sensors or information sources to estimate the
   same state.

5. What assumptions does variance-weighted fusion make?

   The two sensors are assumed to be unbiased, independent, synchronized, and
   measuring the same quantity in the same units and reference frame. Their
   declared variances must also describe their actual uncertainty.

6. Why can incorrect uncertainty values make fusion worse?

   The declared uncertainties determine the fusion weights. Underestimating a
   noisy sensor gives it too much influence, while overestimating a precise
   sensor discards useful information.
   

## Completion Checklist

- ☑️ I can explain mean, standard deviation, variance, and Gaussian noise.
- ☑️ I implemented and understand a moving average.
- ☑️ I implemented and understand an exponential low-pass filter.
- ☑️ I can calculate inverse-variance fusion weights.
- ☑️ I can distinguish smoothing from sensor fusion.
- ☑️ I tested equal, underestimated, and overestimated uncertainty.
- ☑️ I documented the noise-versus-delay tradeoff.
- ☑️ I answered the six explanation questions in my own words.

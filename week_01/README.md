# Week 1 Notes: Sensors, Measurements, and Noise

## Key Terms

- **Ground truth:** The real state used as the reference in a simulation.
- **Measurement:** A sensor's imperfect observation of the state.
- **Estimate:** A calculated belief about the state.
- **Accuracy:** How close measurements are to the true value.
- **Precision:** How closely repeated measurements agree with each other.
- **Noise:** Random, short-term measurement variation.
- **Bias:** A systematic offset from the true value.
- **Drift:** An error that changes or accumulates over time.
- **Outlier:** An unusually large measurement error.
- **RMSE:** A summary of typical error magnitude that penalizes large errors.

## Before Running the Experiment

Write your predictions:

1. What shape do you expect the error plot to have with random noise only?
2. What changes when a positive constant bias is added?
3. What changes when positive drift is added?
4. How strongly will a few outliers affect RMSE?
5. Which errors do you expect averaging to reduce?

## Run the Baseline

```bash
.venv/bin/python -m week_01.sensor_noise
```

Record:

- Samples: 201
- RMSE: 1.470 m
- Number of outliers: 5
- General shape of the error: The error varies randomly, with a gradually
  increasing positive offset caused by bias and drift. Most values remain
  between 0 and 2 m, while outliers create larger peaks from about -4 to 6 m.

## Controlled Experiments

Change one parameter at a time.

### Random Noise Only

```bash
.venv/bin/python -m week_01.sensor_noise \
  --noise-std 1.0 --bias 0 --drift 0 --outlier-probability 0 \
  --output week_01/artifacts/noise_only.png
```

- Prediction: Increasing the noise standard deviation from 0.35 m to 1.0 m
  should produce a wider random spread. Setting the outlier probability to zero
  should remove isolated extreme errors.
- Observation: There are no outliers, but the random errors are spread over
  approximately -3 to 3 m.
- Explanation: A larger standard deviation produces greater random variation.
  Disabling outliers removes extreme spikes, but it does not make the ordinary
  sensor noise smaller.

### Constant Bias Only

```bash
.venv/bin/python -m week_01.sensor_noise \
  --noise-std 0 --bias 1.5 --drift 0 --outlier-probability 0 \
  --output week_01/artifacts/bias_only.png
```

- Prediction: Every measurement should remain 1.5 m above the ground truth.
- Observation: The measurement follows the shape of the ground truth with a
  constant 1.5 m error.
- Explanation: Bias is a systematic offset. Repeated measurements do not remove
  it because every measurement contains the same offset.

### Drift Only

```bash
.venv/bin/python -m week_01.sensor_noise \
  --noise-std 0 --bias 0 --drift 0.15 --outlier-probability 0 \
  --output week_01/artifacts/drift_only.png
```

- Prediction: The difference between the measurements and ground truth should
  increase over time.
- Observation: The error grows linearly from 0 m to 3 m over 20 seconds.
- Explanation: A drift rate of 0.15 m/s adds 0.15 m of error every second. The
  accumulated drift is therefore `0.15 * time`.

### Noise with Outliers

```bash
.venv/bin/python -m week_01.sensor_noise \
  --noise-std 0.3 --bias 0 --drift 0 --outlier-probability 0.1 \
  --output week_01/artifacts/outliers.png
```

- Prediction: Most measurements should stay close to the ground truth, with
  occasional large errors.
- Observation: The simulation generated 19 outliers, creating isolated spikes
  and increasing the RMSE to 1.280 m.
- Explanation: Increasing the outlier probability creates more unusually large
  errors. These errors have a strong effect on RMSE because RMSE squares every
  error before averaging.

## Explain What You Learned

1. Why does collecting more measurements reduce random noise but not remove
   bias?
   
   Collecting independent measurements does not change the noise in each
   measurement, but averaging them can produce a more stable estimate because
   positive and negative zero-mean errors tend to cancel. Bias does not cancel
   because the same systematic offset is present in every measurement.

2. How can you distinguish drift from random noise in an error plot?

   Drift creates a persistent trend in the error, such as an error that grows
   over time. Random noise fluctuates above and below its average without a
   consistent time-dependent trend.

3. Why is RMSE sensitive to outliers?

   RMSE squares each error before calculating the average. Large outlier errors
   therefore contribute much more than ordinary small errors.

4. Why is a sensor measurement not automatically an estimate?

   A measurement is one raw observation from a sensor. An estimate is a belief
   about the true state calculated using measurements, a model, prior
   information, or a combination of them.

5. What additional information or sensor could help correct drift?

   An absolute reference can correct accumulated drift. For a mobile robot,
   examples include GPS, camera or lidar landmarks, motion-capture position, or
   another calibrated absolute-position sensor.

6. How does changing the sampling rate affect the data?

   A higher sampling rate provides more measurements per second and better time
   resolution, which can help capture fast motion. It does not automatically
   make each measurement more accurate, and closely spaced measurements may
   contain correlated noise. A lower sampling rate provides fewer updates and
   may miss rapid changes.

## Completion Checklist

- ☑️ I can distinguish ground truth, measurement, and estimate.
- ☑️ I can explain accuracy versus precision.
- ☑️ I can identify noise, bias, drift, and outliers in a plot.
- ☑️ I can calculate and interpret RMSE.
- ☑️ I changed one parameter at a time and recorded the results.
- ☑️ I answered the five explanation questions in my own words.
- ☑️ I can explain how sampling rate affects measurements.

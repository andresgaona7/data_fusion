# Kalman Filter For Dummies

A Kalman filter estimates the true value of something when both the prediction and the measurement are imperfect.

It combines two things:

1. A model prediction

   "Based on what I know, what should the value be now?"

2. A noisy measurement

   "My sensor says the value is this, but the sensor has some error."

The Kalman filter decides how much to trust each one.

If the sensor is noisy, the filter trusts the prediction more. If the model is uncertain, the filter trusts the measurement more.

## Big Picture

The filter repeats this cycle:

```text
predict -> measure -> correct
predict -> measure -> correct
```

In simple terms:

```text
new estimate = prediction + weighted correction
```

The weight is called the Kalman gain.

## Basic Car Example

Imagine tracking a car's position.

At time `t = 0`, you think the car is at:

```text
position = 0 meters
velocity = 10 meters/second
```

After 1 second, your motion model predicts:

```text
predicted position = 10 meters
```

But your GPS measurement says:

```text
measured position = 12 meters
```

The Kalman filter does not blindly choose `10` or `12`. It blends them based
on uncertainty.

If GPS is pretty reliable, the estimate may become:

```text
estimated position = 11.5 meters
```

If GPS is very noisy, the estimate may become:

```text
estimated position = 10.3 meters
```

## Variables

In a simple one-dimensional Kalman filter:

- $x$ is the value we want to estimate.
- $z$ is the sensor measurement.
- $P$ is uncertainty in our estimate.
- $Q$ is process noise, or how much we distrust the model.
- $R$ is measurement noise, or how much we distrust the sensor.
- $K$ is the Kalman gain.

The word $\text{prior}$ means "before using the new measurement."

The word $\text{posterior}$ means "after using the new measurement."

## The Equations

The scalar Kalman filter has two phases:

```text
predict -> correct
```

### 1. Predict The State

$$x_{\text{prior}} = \text{model prediction}$$

This equation is intentionally general. The formula for $x_{\text{prio4}}$ depends on the application.

For a car position model:

$$x_{\text{prior}} = x_{\text{previous}} + v \Delta \times t$$

For room temperature, a simple model might be:

$$x_{\text{prior}} = x_{\text{previous}}$$

A useful question is:

```text
If I did not get a new sensor measurement, how would I guess the state changed?
```

That answer becomes the model used to calculate $x_{\text{prior}}$.

### 2. Predict The Uncertainty

$$P_{\text{prior}} = P_{\text{previous}} + Q$$

Meaning:

- $P_{\text{prior}}$ is the predicted uncertainty.
- $P_{\text{previous}}$ is the previous uncertainty.
- $Q$ is process noise.

If $Q$ is large, the filter assumes the model prediction may be unreliable.

### 3. Compare With The Measurement

The sensor gives a measurement:

$$z = \text{measured value}$$

The difference between the measurement and the prediction is called the innovation:

$$y = z - x_{\text{prior}}$$

Here $y$ is the innovation. It means "how surprising the measurement is compared with the prediction."

Example:

$$ 
x_{\text{prior}} = 10 \\
z = 12 \\
y = 12 - 10 \\
y = 2 \\
$$

The measurement says the car is `2 meters` farther than predicted.

### 4. Calculate The Kalman Gain

The Kalman gain decides how much to trust the measurement.

$$K = \frac{P_{\text{prior}}}{P_{\text{prior}} + R}$$

Meaning:

- If $K$ is high, trust the measurement more.
- If $K$ is low, trust the prediction more.

Why this works:

- If $R$ is large, the sensor is noisy, so $K$ gets smaller.
- If $P_prior$ is large, the prediction is uncertain, so $K$ gets larger.

### 5. Correct The Estimate

$$x_{\text{posterior}} = x_{\text{prior}} + K \times y$$

Using numbers:

$$
x_{\text{prior}} = 10 \\
z = 12 \\
y = 2 \\
K = 0.5 \\
x_{\text{posterior}} = 10 + 0.5 * 2 \\
x_{\text{posterior}} = 11 \\
$$

The filter moved halfway from the prediction `10` toward the measurement `12`.

If `K = 0.9`, the estimate moves close to the measurement:

$$
x_{\text{posterior}} = 10 + 0.9 * 2 \\
x_{\text{posterior}} = 11.8
$$

If `K = 0.1`, the estimate stays close to the prediction:

$$
x_{\text{posterior}} = 10 + 0.1 * 2 \\
x_{\text{posterior}} = 10.2
$$


### 6. Correct The Uncertainty

$$P_{\text{posterior}} = (1 - K)\times P_{\text{prior}}$$

After the correction, uncertainty usually becomes smaller because the filter
has used a new measurement.

## Where The Posterior Values Go

$x_{\text{posterior}}$ and $P_{\text{posterior}}$ are the outputs of the current step. They also become the inputs to the next step.

After one update:

$$
x_{\text{posterior}} = \text{best estimate after using the measurement} \\
P_{\text{posterior}} = \text{uncertainty of that estimate}
$$

At the next time step:

$$
x_{\text{previous}} = x_{\text{posterior}} \\
P_{\text{previous}} = P_{\text{posterior}}
$$

Then the next prediction uses them:

$$
x_{\text{prior}} = \text{model prediction based on } x_{\text{posterior}} \\
P_{\text{prior}} = P_{\text{posterior}} + Q
$$


For the car example: 

- At time `t = 1`:

$$
x_{\text{posterior}} = 11 \\
P_{\text{posterior}} = 0.5
$$

- At time `t = 2`:

$$
x_{\text{prior}} = 11 + v \times\Delta t \\
P_{\text{prior}} = 0.5 + Q
$$


The loop is:

```text
previous estimate -> predict -> measure -> correct -> posterior
                     ^                                |
                     |________________________________|
```

## Other Applications

A Kalman filter is not only for position and velocity. It works whenever you
have:

```text
state you want to estimate
+ imperfect model prediction
+ noisy measurement
```

The state can be almost anything. What changes is the meaning of $x$ and the
model used to calculate $x_{\text{prior}}$.

### Room Temperature

You want to estimate the true room temperature.

$
x = \text{true room temperature} \\
x_{\text{prior}} = \text{previous temperature estimate} \\
z = \text{thermometer reading}
$

If the thermometer says `23.5 C`, but the previous estimate was `22.8 C`, the Kalman filter decides how much to move toward `23.5 C`.

### Battery Charge

You want to estimate a phone or robot battery percentage.

$
x = \text{battery charge percentage} \\
x_{\text{prior}} = \text{previous battery estimate} - \text{estimated usage} \\
z = \text{voltage-based battery reading}
$

Battery voltage can be noisy, so the filter balances the estimated battery usage against the sensor reading.

### Drone Altitude

You want to estimate how high a drone is.

$
x = \text{altitude} \\
x_{\text{prior}} = \text{previous altitude} + \text{vertical speed} \times\Delta t \\
z = \text{barometer or GPS altitude}
$

The barometer may drift, GPS may jump, and the motion model may be imperfect.
The Kalman filter combines them into one better altitude estimate.

### Stock Price Trend

You want to estimate a smoother hidden trend behind a noisy price signal.

$
x = \text{hidden true price trend} \\
x_{\text{prior}} = \text{previous trend estimate} \\
z = \text{observed market price}
$

Raw prices jump around because of noise. A Kalman filter can estimate a smoother underlying trend.

This does not magically predict the market. It only estimates a hidden signal from noisy observations.

### Robot Orientation

You want to estimate a robot's heading angle.

$
x = \text{robot heading angle} \\
x_{\text{prior}} = \text{previous angle} + \text{gyro rate} \times\Delta t \\
z = \text{compass angle}
$

Gyroscopes drift over time. Compasses are noisy and can be disturbed. The
Kalman filter blends both sources.

## Same Pattern Every Time

Plain-text version:

```text
Prediction:
```
$$
x_{\text{prior}} = \text{model prediction} \\ 
P_{\text{prior}} = P_{\text{previous}} + Q
$$

```
Measurement difference:
```

$$y = z - x_{\text{prior}}$$

```
Kalman gain:
```

$$K = \frac{P_{\text{prior}}}{P_{\text{prior}} + R} $$

```
Correction:
```

$$
x_{\text{posterior}} = x_{\text{prior}} + K \times y \\
P_{\text{posterior}} = (1 - K) \times P_{\text{prior}}
$$

The structure stays the same:

```text
Use a model to predict.
Use a sensor to correct.
Use uncertainty to decide how much to trust each one.
```

## Key Idea

A practical way to think about a Kalman filter is:

> It is a smart average where the weights change based on uncertainty.

The Kalman gain controls that weighting:

- High Kalman gain: trust the measurement more.
- Low Kalman gain: trust the prediction more.

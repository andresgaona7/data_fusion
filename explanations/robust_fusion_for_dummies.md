# Robust Fusion For Dummies

Robust fusion means sensor fusion that does not blindly trust every sensor
measurement.

A normal EKF already combines prediction and measurements. Robust fusion adds
one extra question before using a measurement:

```text
Does this measurement make sense, given what the filter currently believes?
```

If the answer is yes, the filter uses the measurement.

If the answer is no, the filter rejects the measurement and keeps predicting
with the remaining sensors.

This is useful because real robots get bad data:

- GPS can jump to the wrong place.
- Compass readings can be distorted.
- Sensor packets can arrive late.
- Measurements can disappear for a few seconds.
- The filter can become too confident in a wrong estimate.

Week 11 focuses on detecting those problems using residuals, innovation
covariance, normalized innovation squared, and simple timing checks.

## Big Picture

The robust EKF repeats this cycle:

```text
predict -> receive measurement -> check measurement -> accept or reject
```

In simple words:

```text
Use good measurements.
Reject measurements that are too surprising or too late.
```

The important part is that "too surprising" is not based only on raw distance.
It is based on distance compared with uncertainty.

## How Different Sensor Frequencies Work Together

Real robots usually do not receive every sensor measurement at the same time.
Each sensor has its own frequency.

In this lesson, the default sensor frequencies are:

```text
Encoders: 20 Hz -> every 0.05 s
Gyro:     20 Hz -> every 0.05 s
Compass:   2 Hz -> every 0.50 s
GPS:       1 Hz -> every 1.00 s
```

The EKF does not wait until all sensors report together. It treats each sensor
reading as a timestamped event.

Example timeline:

```text
t = 0.00 s   encoder, gyro, compass, GPS
t = 0.05 s   encoder, gyro
t = 0.10 s   encoder, gyro
t = 0.15 s   encoder, gyro
t = 0.20 s   encoder, gyro
...
t = 0.50 s   encoder, gyro, compass
...
t = 1.00 s   encoder, gyro, compass, GPS
```

At each timestamp, the EKF first predicts from the previous time to the current
time:

$$
\Delta t =
t_{\text{current}} - t_{\text{previous}}
$$

Then it handles the sensor that arrived:

```text
encoder -> update latest forward speed
gyro    -> update latest yaw rate
compass -> correct heading
GPS     -> correct x and y position
```

So the high-frequency sensors keep the estimate moving, and the low-frequency
sensors correct accumulated drift.

## Fast Sensors: Encoders And Gyro

Encoders and gyro run at `20 Hz`, so they report every:

$$
\frac{1}{20} = 0.05 \text{ s}
$$

They are fast relative sensors.

Relative means:

```text
They tell you how the robot is moving, not exactly where it is globally.
```

The encoders estimate forward speed:

$$
v
$$

The gyro estimates yaw rate:

$$
\omega
$$

The EKF uses them to predict:

$$
x_{\text{next}} =
x + v \Delta t \cos(\theta)
$$

$$
y_{\text{next}} =
y + v \Delta t \sin(\theta)
$$

$$
\theta_{\text{next}} =
\theta + \omega \Delta t
$$

Fast sensors make the estimate smooth and responsive.

But fast does not mean perfect. If the encoder speed has a small bias, or the
gyro yaw rate has a small bias, the error is used many times. That repeated
error becomes drift.

## Slow Sensors: Compass And GPS

Compass and GPS run more slowly.

The compass runs at `2 Hz`:

$$
\frac{1}{2} = 0.50 \text{ s}
$$

GPS runs at `1 Hz`:

$$
\frac{1}{1} = 1.00 \text{ s}
$$

They are slower absolute sensors.

Absolute means:

```text
They give a direct correction to a real-world quantity.
```

Compass corrects heading:

$$
\theta
$$

GPS corrects position:

$$
\begin{bmatrix}
x \\
y
\end{bmatrix}
$$

The useful pattern is:

```text
fast relative sensors  -> smooth short-term prediction
slow absolute sensors  -> occasional long-term correction
```

If the robot only had GPS, the estimate would update slowly and jump around.

If the robot only had encoders and gyro, the estimate would look smooth but
drift over time.

Together, they are better:

```text
encoders + gyro = smooth motion
GPS + compass   = drift correction
EKF             = timestamped way to combine them
```

## Numerical Example 1: Fast Prediction Between Slow GPS Updates

Suppose the robot starts at:

$$
x = 0 \text{ m}
$$

$$
y = 0 \text{ m}
$$

$$
\theta = 0 \text{ rad}
$$

At:

$$
t = 0.05 \text{ s}
$$

the encoder reports:

$$
v = 1.0 \text{ m/s}
$$

and the gyro reports:

$$
\omega = 0.0 \text{ rad/s}
$$

Since:

$$
\Delta t = 0.05 \text{ s}
$$

the EKF predicts:

$$
x_{\text{next}}
=
0 + 1.0(0.05)\cos(0)
=
0.05 \text{ m}
$$

$$
y_{\text{next}}
=
0 + 1.0(0.05)\sin(0)
=
0.00 \text{ m}
$$

The robot moved about `5 cm`.

This prediction keeps happening every `0.05 s`.

After 1 second, GPS finally arrives. Suppose the EKF prediction is:

$$
\hat{\mathbf{z}} =
\begin{bmatrix}
1.00 \\
0.00
\end{bmatrix}
$$

and GPS says:

$$
\mathbf{z}_{\text{gps}} =
\begin{bmatrix}
0.85 \\
0.10
\end{bmatrix}
$$

The GPS residual is:

$$
\mathbf{r} =
\begin{bmatrix}
0.85 \\
0.10
\end{bmatrix}
-
\begin{bmatrix}
1.00 \\
0.00
\end{bmatrix}
=
\begin{bmatrix}
-0.15 \\
0.10
\end{bmatrix}
$$

The EKF uses this residual to gently correct the position. It does not jump
blindly to GPS. The correction size depends on the uncertainty in the EKF and
the uncertainty in GPS.

This is why different frequencies work well together:

```text
20 Hz encoders and gyro predict many small motion steps.
1 Hz GPS occasionally pulls the long-term position back toward reality.
```

## Why Robust Fusion Matters More With Slow Sensors

A slow absolute sensor can have a large effect because it is one of the few
measurements that corrects drift.

If a bad GPS point arrives once per second and the EKF accepts it blindly, it
can pull the whole trajectory in the wrong direction.

That is why Week 11 checks GPS and compass measurements before applying them.

Fast sensors keep the estimate alive between updates. Robust checks stop bad
slow measurements from damaging the estimate.

## Basic Robot Example

Imagine a robot driving outside.

The EKF estimate says:

```text
estimated position = [10 m, 5 m]
```

Then GPS reports:

```text
GPS position = [10.4 m, 5.3 m]
```

That GPS point is close to the estimate, so it probably makes sense.

But now imagine GPS reports:

```text
GPS position = [18 m, -2 m]
```

That is far away. It may be a GPS glitch.

The robust filter does not immediately say:

```text
GPS is wrong.
```

Instead, it asks:

```text
Is this GPS point far away compared with the uncertainty I expected?
```

That comparison is the main math in this lesson.

## The State

The robot state is:

$$
\mathbf{x} =
\begin{bmatrix}
x \\
y \\
\theta
\end{bmatrix}
$$

Meaning:

- $x$ is global position in meters.
- $y$ is global position in meters.
- $\theta$ is heading in radians.

The covariance matrix is:

$$
\mathbf{P}
$$

This stores how uncertain the filter is about $x$, $y$, and $\theta$.

Small covariance means:

```text
I am confident.
```

Large covariance means:

```text
I am uncertain.
```

## Prediction Step

Between measurements, the EKF predicts motion using speed and yaw rate:

$$
x_{\text{next}} =
x + v \Delta t \cos(\theta)
$$

$$
y_{\text{next}} =
y + v \Delta t \sin(\theta)
$$

$$
\theta_{\text{next}} =
\theta + \omega \Delta t
$$

Where:

- $v$ is forward speed.
- $\omega$ is yaw rate.
- $\Delta t$ is elapsed time.

The covariance also grows:

$$
\mathbf{P}_{\text{next}} =
\mathbf{F}\mathbf{P}\mathbf{F}^T + \mathbf{Q}
$$

Meaning:

- $\mathbf{F}$ describes how uncertainty moves through the motion model.
- $\mathbf{Q}$ is process noise.
- Process noise means "motion prediction is not perfect."

## Measurement Step

GPS measures position:

$$
\mathbf{z}_{\text{gps}} =
\begin{bmatrix}
z_x \\
z_y
\end{bmatrix}
$$

The EKF predicted position:

$$
\hat{\mathbf{z}}_{\text{gps}} =
\begin{bmatrix}
\hat{x} \\
\hat{y}
\end{bmatrix}
$$

The residual is:

$$
\mathbf{r} =
\mathbf{z} - \hat{\mathbf{z}}
$$

The residual means:

```text
How different is the measurement from what I expected?
```

## Numerical Example 2: A Normal GPS Measurement

Suppose the EKF predicts:

$$
\hat{\mathbf{z}} =
\begin{bmatrix}
10.0 \\
5.0
\end{bmatrix}
$$

GPS measures:

$$
\mathbf{z} =
\begin{bmatrix}
10.4 \\
5.3
\end{bmatrix}
$$

The residual is:

$$
\mathbf{r} =
\begin{bmatrix}
10.4 \\
5.3
\end{bmatrix}
-
\begin{bmatrix}
10.0 \\
5.0
\end{bmatrix}
=
\begin{bmatrix}
0.4 \\
0.3
\end{bmatrix}
$$

The raw GPS difference is:

$$
\sqrt{0.4^2 + 0.3^2}
=
\sqrt{0.16 + 0.09}
=
0.5 \text{ m}
$$

This looks reasonable, but the robust filter still checks it statistically.

## Innovation Covariance

The innovation covariance is:

$$
\mathbf{S} =
\mathbf{H}\mathbf{P}\mathbf{H}^T + \mathbf{R}
$$

Meaning:

- $\mathbf{P}$ is the filter's uncertainty.
- $\mathbf{R}$ is the sensor's uncertainty.
- $\mathbf{H}$ maps the state into measurement space.
- $\mathbf{S}$ is the expected uncertainty of the residual.

For GPS, the measurement only sees $x$ and $y$, not heading. So:

$$
\mathbf{H} =
\begin{bmatrix}
1 & 0 & 0 \\
0 & 1 & 0
\end{bmatrix}
$$

If the EKF is uncertain and GPS is noisy, then $\mathbf{S}$ is large.

If the EKF is confident and GPS is accurate, then $\mathbf{S}$ is small.

## Numerical Example 3: Innovation Covariance

Suppose the filter's position uncertainty is:

$$
\mathbf{P}_{xy} =
\begin{bmatrix}
0.25 & 0 \\
0 & 0.25
\end{bmatrix}
$$

This means the standard deviation is:

$$
\sqrt{0.25} = 0.5 \text{ m}
$$

Suppose GPS measurement variance is:

$$
\mathbf{R} =
\begin{bmatrix}
0.25 & 0 \\
0 & 0.25
\end{bmatrix}
$$

Then:

$$
\mathbf{S} =
\mathbf{P}_{xy} + \mathbf{R}
=
\begin{bmatrix}
0.25 & 0 \\
0 & 0.25
\end{bmatrix}
+
\begin{bmatrix}
0.25 & 0 \\
0 & 0.25
\end{bmatrix}
=
\begin{bmatrix}
0.50 & 0 \\
0 & 0.50
\end{bmatrix}
$$

The expected residual uncertainty is now larger because both the filter and GPS
have uncertainty.

## Normalized Innovation Squared

The normalized innovation squared, or NIS, is:

$$
\text{NIS} =
\mathbf{r}^T \mathbf{S}^{-1} \mathbf{r}
$$

This is a statistical distance.

In simple words:

```text
NIS = residual size measured in uncertainty units
```

A raw residual of `1 meter` may be acceptable if GPS is noisy.

A raw residual of `1 meter` may be suspicious if GPS is supposed to be very
accurate.

NIS handles that difference.

## Numerical Example 4: NIS For A Good GPS Point

Use the residual from earlier:

$$
\mathbf{r} =
\begin{bmatrix}
0.4 \\
0.3
\end{bmatrix}
$$

Use:

$$
\mathbf{S} =
\begin{bmatrix}
0.50 & 0 \\
0 & 0.50
\end{bmatrix}
$$

The inverse is:

$$
\mathbf{S}^{-1} =
\begin{bmatrix}
2.0 & 0 \\
0 & 2.0
\end{bmatrix}
$$

Now calculate:

$$
\text{NIS}
=
\begin{bmatrix}
0.4 & 0.3
\end{bmatrix}
\begin{bmatrix}
2.0 & 0 \\
0 & 2.0
\end{bmatrix}
\begin{bmatrix}
0.4 \\
0.3
\end{bmatrix}
$$

This becomes:

$$
\text{NIS}
=
2(0.4^2) + 2(0.3^2)
$$

$$
\text{NIS}
=
2(0.16) + 2(0.09)
=
0.32 + 0.18
=
0.50
$$

The Week 11 default gate threshold is:

$$
9.21
$$

Since:

$$
0.50 < 9.21
$$

the GPS measurement is accepted.

## Numerical Example 5: NIS For A Bad GPS Outlier

Now suppose GPS says:

$$
\mathbf{z} =
\begin{bmatrix}
14.0 \\
1.0
\end{bmatrix}
$$

The EKF expected:

$$
\hat{\mathbf{z}} =
\begin{bmatrix}
10.0 \\
5.0
\end{bmatrix}
$$

The residual is:

$$
\mathbf{r} =
\begin{bmatrix}
4.0 \\
-4.0
\end{bmatrix}
$$

Using the same $\mathbf{S}^{-1}$:

$$
\text{NIS}
=
2(4.0^2) + 2((-4.0)^2)
$$

$$
\text{NIS}
=
2(16) + 2(16)
=
64
$$

Since:

$$
64 > 9.21
$$

the GPS measurement is rejected.

The filter is not saying:

```text
This GPS point is mathematically impossible.
```

It is saying:

```text
This GPS point is too surprising compared with the uncertainty assumptions.
```

## Why The Threshold Is 9.21

For a 2D GPS measurement, the residual has two components:

$$
x \text{ error and } y \text{ error}
$$

The NIS approximately follows a chi-square distribution with 2 degrees of
freedom when the filter assumptions are correct.

The value:

$$
9.21
$$

is approximately the 99 percent threshold for 2D measurements.

In practical language:

```text
If the model and noise settings are correct, a valid GPS point should usually
have NIS below 9.21.
```

This does not make the threshold magic. It is a tuning choice. A lower
threshold rejects more measurements. A higher threshold accepts more
measurements.

## Compass Example

Compass measures heading:

$$
z_{\theta} = \text{measured heading}
$$

The EKF has an estimated heading:

$$
\hat{\theta} = \text{estimated heading}
$$

The residual is:

$$
r = z_{\theta} - \hat{\theta}
$$

But angles wrap around. For example:

```text
+179 degrees and -179 degrees are only 2 degrees apart.
```

So the code wraps the angle residual:

$$
r = \text{wrap}(z_{\theta} - \hat{\theta})
$$

## Numerical Example 6: Compass Wrapping

Suppose:

$$
\hat{\theta} = 179^\circ
$$

and:

$$
z_{\theta} = -179^\circ
$$

Without wrapping:

$$
r = -179^\circ - 179^\circ = -358^\circ
$$

That looks huge, but it is wrong.

With wrapping:

$$
r = 2^\circ
$$

That is the real angular difference.

This matters because a fake huge compass residual could cause a good compass
measurement to be rejected.

## Delayed Measurements

Week 11 also rejects measurements that arrive too late.

The code checks:

$$
t_{\text{true}} < t_{\text{filter}} - t_{\text{max delay}}
$$

Meaning:

```text
Was this measurement taken too far in the past?
```

If yes, the measurement is rejected as delayed.

## Numerical Example 7: Delayed GPS

Suppose:

$$
t_{\text{filter}} = 8.00 \text{ s}
$$

The GPS measurement was actually taken at:

$$
t_{\text{true}} = 7.60 \text{ s}
$$

The allowed delay is:

$$
t_{\text{max delay}} = 0.20 \text{ s}
$$

The cutoff is:

$$
8.00 - 0.20 = 7.80 \text{ s}
$$

Since:

$$
7.60 < 7.80
$$

the GPS measurement is too old and is rejected.

The important point:

```text
A delayed measurement may have been correct when it was recorded, but it is
not safe to apply it directly to the current state.
```

Handling delayed measurements properly requires rewinding and replaying the
filter. Week 11 uses the simpler approach: reject stale measurements.

## Missing Measurements

Missing measurements are easier than bad measurements.

If GPS does not arrive, the filter simply does not do a GPS correction.

It keeps predicting with encoders and gyro:

```text
no GPS -> no GPS update -> keep predicting
```

The downside is drift. Without absolute corrections, dead reckoning errors can
grow.

## What Happens When A Measurement Is Accepted

If GPS or compass passes the robust checks, the EKF applies the normal Kalman
update:

$$
\mathbf{K} =
\mathbf{P}\mathbf{H}^T\mathbf{S}^{-1}
$$

$$
\mathbf{x}_{\text{updated}} =
\mathbf{x}_{\text{predicted}} + \mathbf{K}\mathbf{r}
$$

$$
\mathbf{P}_{\text{updated}} =
(\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}
$$

Meaning:

- $\mathbf{K}$ is the Kalman gain.
- A larger gain moves the estimate more toward the measurement.
- A smaller gain keeps the estimate closer to the prediction.
- The covariance usually gets smaller after using a good measurement.

## What Happens When A Measurement Is Rejected

If a measurement is rejected:

```text
do not update state
do not shrink covariance using that measurement
continue to the next sensor event
```

The rejected measurement is logged with a reason:

```text
gated
```

or:

```text
delayed
```

This is important for debugging. If many measurements are rejected, something
may be wrong with the sensor, the covariance tuning, or the motion model.

## Accuracy Versus Consistency

Accuracy means:

```text
How close is the estimate to the true robot position?
```

Consistency means:

```text
Does the filter's reported uncertainty match its actual error?
```

A filter can be accurate but inconsistent.

For example, it may get lucky and be close to truth while claiming it is much
more certain than it should be.

A filter can also be consistent but not very accurate.

For example, it may have large errors but honestly report large uncertainty.

## Numerical Example 8: Consistency

Suppose the position error is:

$$
e = 0.8 \text{ m}
$$

The filter reports a position standard deviation of:

$$
\sigma = 0.5 \text{ m}
$$

A rough 2-sigma bound is:

$$
2\sigma = 1.0 \text{ m}
$$

Since:

$$
0.8 < 1.0
$$

the error is inside the 2-sigma bound.

Now suppose the error is:

$$
e = 1.8 \text{ m}
$$

but the filter still reports:

$$
\sigma = 0.5 \text{ m}
$$

The 2-sigma bound is still:

$$
1.0 \text{ m}
$$

Since:

$$
1.8 > 1.0
$$

the filter is probably overconfident.

## How This Connects To Week 11 Results

The baseline Week 11 run reported:

```text
Robust EKF position RMSE: 0.289 m
Ungated EKF position RMSE: 0.661 m
Rejected updates: {'gps': 6}
```

This means the robust EKF performed better because it rejected suspicious GPS
updates instead of letting them pull the estimate away from the real path.

When gating was disabled:

```text
Robust EKF position RMSE: 0.661 m
Position errors inside 2-sigma bound: 47.3%
```

This means corrupted GPS updates hurt the estimate, and the filter's reported
uncertainty did not cover the actual errors often enough.

## Common Mistakes

### Mistake 1: Thinking Large Residual Always Means Bad Measurement

A residual is only large or small relative to uncertainty.

If GPS has high noise, a `2 m` residual may be acceptable.

If GPS has low noise, a `2 m` residual may be suspicious.

That is why the lesson uses:

$$
\text{NIS} =
\mathbf{r}^T \mathbf{S}^{-1} \mathbf{r}
$$

instead of only checking raw distance.

### Mistake 2: Thinking Rejected Means Impossible

Rejected means:

```text
This measurement does not fit the current model and uncertainty assumptions.
```

The measurement could be wrong.

The filter could also be wrong.

If many good-looking measurements are rejected, check the tuning of
$\mathbf{P}$, $\mathbf{Q}$, and $\mathbf{R}$.

### Mistake 3: Making Covariance Too Small

If covariance is too small, the filter becomes overconfident.

Then normal measurements can look suspicious because $\mathbf{S}$ becomes too
small.

That can cause good measurements to be rejected.

### Mistake 4: Accepting Delayed Data As Current Data

A delayed GPS measurement describes where the robot was in the past.

Applying it to the current state can pull the estimate backward or sideways.

Week 11 avoids that by rejecting measurements that are too stale.

## The Whole Lesson In One Sentence

Robust fusion uses uncertainty to decide whether each measurement deserves to
correct the EKF.

The key equation is:

$$
\text{NIS} =
\mathbf{r}^T \mathbf{S}^{-1} \mathbf{r}
$$

where:

- $\mathbf{r}$ says how different the measurement is.
- $\mathbf{S}$ says how different it was expected to be.
- The threshold decides whether the measurement is accepted or rejected.

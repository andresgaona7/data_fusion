# Extended Kalman Filter For Dummies

An Extended Kalman Filter, or EKF, is a Kalman filter for problems where the
motion or sensor model is not a straight-line formula.

A normal Kalman filter works best when the equations are linear. Linear means
the relationship is simple, like:

```text
new position = old position + velocity * time
```

But many real systems are nonlinear. For example, a robot moving in 2D uses its
heading angle:

```text
x_next = x + speed * dt * cos(heading)
y_next = y + speed * dt * sin(heading)
heading_next = heading + turn_rate * dt
```

The `cos(heading)` and `sin(heading)` terms make the motion nonlinear.

The EKF handles this by doing two things:

1. It keeps the real nonlinear model for predicting the state.
2. It creates a local straight-line approximation to update uncertainty.

That local approximation is the main difference between a Kalman filter and an
Extended Kalman Filter.

## Big Picture

The EKF repeats the same basic cycle as a regular Kalman filter:

```text
predict -> measure -> correct
predict -> measure -> correct
```

The difference is what happens during prediction:

```text
use nonlinear model -> approximate nearby behavior -> update uncertainty
```

In simple words:

```text
The EKF follows the curve, but estimates uncertainty with a local straight line.
```

## Basic Robot Example

Imagine a small robot driving on the floor.

The robot state is:

```text
state = [x, y, heading]
```

Meaning:

- `x` is the robot's horizontal position.
- `y` is the robot's vertical position.
- `heading` is the direction the robot is facing.

The robot has wheel commands that tell it how fast to move and turn. The motion
model predicts where the robot should be next:

```text
x_next = x + speed * dt * cos(heading)
y_next = y + speed * dt * sin(heading)
heading_next = heading + turn_rate * dt
```

Then GPS gives a noisy position measurement:

```text
z = [measured x, measured y]
```

The GPS does not directly measure heading. It only tells the filter where the
robot seems to be in `x` and `y`.

The EKF combines:

```text
robot motion prediction
+ noisy GPS measurement
+ uncertainty about both
= better estimate of [x, y, heading]
```

## Why The Normal Kalman Filter Is Not Enough

A normal Kalman filter wants models that can be written as matrices:

```text
state_prior = F * state_previous
z_expected = H * state_prior
```

That works nicely when the model is linear.

But the robot motion model has `sin()` and `cos()`:

```text
x_next = x + speed * dt * cos(heading)
y_next = y + speed * dt * sin(heading)
```

That means the effect of heading changes depending on the current heading.

For example:

- If the robot faces east, moving forward mostly changes `x`.
- If the robot faces north, moving forward mostly changes `y`.
- If the robot faces diagonally, moving forward changes both.

The same forward speed has different effects in different directions.

That is why the EKF uses a nonlinear function for prediction.

## How To Know If A Model Is Nonlinear

To decide whether you need an EKF, look at the equations.

First, find the state variables.

For a robot, the state might be:

$$
\text{state} =
\begin{bmatrix}
x_{\text{position}} \\
y_{\text{position}} \\
\text{heading}
\end{bmatrix}
$$

Then ask:

```text
Are the state variables only multiplied by constants and added together?
```

If yes, the model is linear.

If a state variable goes inside a curved operation, the model is nonlinear.

Common nonlinear operations are:

```text
sin()
cos()
tan()
sqrt()
atan2()
variable * variable
variable^2
division by a variable
```

### Linear Motion Model Example

This motion model is linear:

$$
x_{\text{next}} = x + \text{velocity} \times dt
$$

$$
\text{velocity}_{\text{next}} = \text{velocity}
$$

If the state is:

$$
\text{state} =
\begin{bmatrix}
x \\
\text{velocity}
\end{bmatrix}
$$

then the state variables `x` and `velocity` are only multiplied by constants
and added.

There is no `sin()`, `cos()`, `sqrt()`, power, or division by a state variable.

So this motion model is linear.

### Nonlinear Motion Model Example

This robot motion model is nonlinear:

$$
x_{\text{next}} =
x_{\text{position}} + \text{speed} \times dt \times \cos(\text{heading})
$$

$$
y_{\text{next}} =
y_{\text{position}} + \text{speed} \times dt \times \sin(\text{heading})
$$

If the state is:

$$
\text{state} =
\begin{bmatrix}
x_{\text{position}} \\
y_{\text{position}} \\
\text{heading}
\end{bmatrix}
$$

then `heading` is a state variable.

Because `heading` is inside `cos()` and `sin()`, the motion model is nonlinear.

### Linear Sensor Model Example

The same check works for the sensor model.

A GPS sensor model can be linear:

$$
z =
\begin{bmatrix}
x_{\text{position}} \\
y_{\text{position}}
\end{bmatrix}
$$

This is linear because GPS directly measures position. It just extracts
`x_position` and `y_position` from the state.

There is no curved operation.

### Nonlinear Sensor Model Example

A radar sensor model is often nonlinear.

The state might be:

$$
\text{state} =
\begin{bmatrix}
x_{\text{position}} \\
y_{\text{position}} \\
x_{\text{velocity}} \\
y_{\text{velocity}}
\end{bmatrix}
$$

But radar may measure range and angle:

$$
\text{range} =
\sqrt{x_{\text{position}}^2 + y_{\text{position}}^2}
$$

$$
\text{angle} =
\text{atan2}(y_{\text{position}}, x_{\text{position}})
$$

This sensor model is nonlinear because it uses:

```text
sqrt()
state variables squared
atan2()
```

### Simple Rule

Use this quick test:

```text
1. Find the state variables.
2. Look at the motion model and sensor model separately.
3. Ask whether the state variables are only multiplied by constants and added.
```

If yes, that model is linear.

If a state variable is inside `sin()`, `cos()`, `sqrt()`, `atan2()`, squared,
multiplied by another state variable, or used in a denominator, that model is
nonlinear.

For the simple 2D robot in this note:

```text
motion model: nonlinear, because heading is inside sin() and cos()
GPS sensor model: linear, because GPS directly measures x_position and y_position
```

## Variables

In an EKF:

- $x$ is the state we want to estimate.
- $z$ is the sensor measurement.
- $P$ is uncertainty in the state estimate.
- $Q$ is process noise, or how much we distrust the motion model.
- $R$ is measurement noise, or how much we distrust the sensor.
- $K$ is the Kalman gain.
- $f$ is the nonlinear motion model.
- $h$ is the measurement model.
- $F$ is the Jacobian of the motion model.
- $H$ is the Jacobian of the measurement model.

The word $\text{prior}$ means "before using the new measurement."

The word $\text{posterior}$ means "after using the new measurement."

## The New Idea: Local Linearization

Local linearization means:

```text
Take a curved function and approximate it with a straight line nearby.
```

This is like saying:

```text
The road may curve, but over a very short distance it almost looks straight.
```

The EKF does this around the current estimate.

If the current estimate is close to the truth and the time step is small, the
local approximation is usually good.

If the current estimate is very wrong, or the robot turns a lot before the next
update, the approximation can become inaccurate.

## What Is A Jacobian?

A Jacobian is a matrix of derivatives.

For EKF purposes, think of it as an answer to this question:

```text
If my current estimate is a little wrong, how will that small error affect the next prediction?
```

For the robot state:

```text
state = [x, y, heading]
```

The motion Jacobian is called $F$:

```text
F = df/dx
```

It describes how small errors in `x`, `y`, and `heading` affect the next
predicted `x`, `y`, and `heading`.

For the simple 2D robot motion model, the prediction is:

```text
x_next = x + speed * dt * cos(heading)
y_next = y + speed * dt * sin(heading)
heading_next = heading + turn_rate * dt
```

The Jacobian asks:

```text
How does each next state change if each current state changes a little?
```

Since the current state is:

```text
[x, y, heading]
```

the Jacobian is built from partial derivatives:

```text
F =
[d(x_next)/dx,       d(x_next)/dy,       d(x_next)/d(heading)]
[d(y_next)/dx,       d(y_next)/dy,       d(y_next)/d(heading)]
[d(heading_next)/dx, d(heading_next)/dy, d(heading_next)/d(heading)]
```

For the first row:

```text
x_next = x + speed * dt * cos(heading)
```

The derivatives are:

```text
d(x_next)/dx = 1
d(x_next)/dy = 0
d(x_next)/d(heading) = -speed * dt * sin(heading)
```

Why the negative sine appears:

```text
derivative of cos(heading) = -sin(heading)
```

So the first row is:

```text
[1, 0, -speed * dt * sin(heading)]
```

For the second row:

```text
y_next = y + speed * dt * sin(heading)
```

The derivatives are:

```text
d(y_next)/dx = 0
d(y_next)/dy = 1
d(y_next)/d(heading) = speed * dt * cos(heading)
```

Why cosine appears:

```text
derivative of sin(heading) = cos(heading)
```

So the second row is:

```text
[0, 1, speed * dt * cos(heading)]
```

For the third row:

```text
heading_next = heading + turn_rate * dt
```

If `turn_rate` is a control input, not part of the state, then:

```text
d(heading_next)/dx = 0
d(heading_next)/dy = 0
d(heading_next)/d(heading) = 1
```

So the third row is:

```text
[0, 0, 1]
```

Putting the rows together gives:

```text
F =
[1, 0, -speed * dt * sin(heading)]
[0, 1,  speed * dt * cos(heading)]
[0, 0,  1]
```

This matrix is not the motion prediction itself. It is the local straight-line
approximation used to move uncertainty forward.

## The EKF Equations

The EKF has two phases:

```text
predict -> correct
```

One notation detail matters here:

$$
\text{state} =
\begin{bmatrix}
x_{\text{position}} \\
y_{\text{position}} \\
\text{heading}
\end{bmatrix}
$$

So in this section, `state_prior` means the whole predicted state vector. It
does not mean only the robot's `x_position`.

### 1. Predict The State

The EKF predicts the next state using the nonlinear model:

$$
\text{state}_{\text{prior}} =
f(\text{state}_{\text{previous}}, \text{control})
$$

Here:

- `state_previous` is the previous estimate of `[x_position, y_position, heading]`.
- `control` is the input, such as wheel speeds.
- `f` is the nonlinear motion model.

For the robot:

$$
\text{state}_{\text{prior}} =
\begin{bmatrix}
x_{\text{position}} + \text{speed} \times dt \times \cos(\text{heading}) \\
y_{\text{position}} + \text{speed} \times dt \times \sin(\text{heading}) \\
\text{heading} + \text{turn\_rate} \times dt
\end{bmatrix}
$$

This step follows the real curved motion model.

### 2. Predict The Uncertainty

The EKF also predicts how uncertain that new state estimate is.

This is where the Jacobian is used:

$$P_{\text{prior}} = F P_{\text{previous}} F^T + Q$$

Meaning:

- $P_{\text{previous}}$ is the uncertainty before prediction.
- $F$ describes how small state errors move through the motion model.
- $F^T$ is the transpose of $F$.
- $Q$ is extra uncertainty added by imperfect motion modeling.
- $P_{\text{prior}}$ is the predicted uncertainty after motion.

This equation does not predict the robot position directly. The position was
already predicted by:

$$
\text{state}_{\text{prior}} =
f(\text{state}_{\text{previous}}, \text{control})
$$

This equation predicts the uncertainty around that new state.

If $Q$ is large, the filter is saying:

```text
I do not fully trust the motion model, so uncertainty should grow more.
```

### 3. Predict What The Sensor Should See

Before using the real sensor reading, the EKF does one important extra step.

It asks:

```text
If my predicted state were correct, what should the sensor report?
```

This is not a new measurement. It is an imaginary measurement created from the
filter's own prediction.

Think of it like this:

```text
The robot thinks: "I believe I am at this position and heading."
The filter asks: "If that belief is true, what should GPS show?"
```

That predicted sensor reading is called the expected measurement:

$$
z_{\text{expected}} = h(\text{state}_{\text{prior}})
$$

Here:

- `state_prior` is the predicted robot state.
- `h` is the sensor model.
- `z_expected` is the measurement the filter expects to see.

The sensor model `h` is just a function that converts from state space to
sensor space.

That sounds abstract, but the idea is simple:

```text
state space  = what the filter tracks internally
sensor space = what the sensor is able to report
```

For this robot:

$$
\text{state}_{\text{prior}} =
\begin{bmatrix}
x_{\text{position prior}} \\
y_{\text{position prior}} \\
\text{heading}_{\text{prior}}
\end{bmatrix}
$$

But GPS does not report the whole state. GPS only reports position.

For GPS, the measurement is only position:

$$
z =
\begin{bmatrix}
x_{\text{position}} \\
y_{\text{position}}
\end{bmatrix}
$$

So the GPS sensor model simply extracts the position part of the predicted
state:

$$
h(\text{state}_{\text{prior}}) =
\begin{bmatrix}
x_{\text{position prior}} \\
y_{\text{position prior}}
\end{bmatrix}
$$

GPS does not directly include heading, so the expected GPS reading contains
only the predicted position.

Example:

If the EKF predicted:

$$
\text{state}_{\text{prior}} =
\begin{bmatrix}
10.0 \\
4.0 \\
0.7
\end{bmatrix}
$$

that means:

```text
predicted x_position = 10.0
predicted y_position = 4.0
predicted heading = 0.7 radians
```

GPS cannot see the heading, so the expected GPS reading is only:

$$
z_{\text{expected}} =
\begin{bmatrix}
10.0 \\
4.0
\end{bmatrix}
$$

This gives the EKF something fair to compare against the real GPS reading.
Without this step, the filter would be comparing different kinds of things:

```text
full robot state [x_position, y_position, heading]
vs.
GPS reading [x_position, y_position]
```

The measurement model `h` makes both sides match.

### 4. Compare With The Real Measurement

Now the real sensor gives an actual measurement:

$$
z_{\text{actual}} = \text{real sensor measurement}
$$

The difference between what the sensor actually reported and what the filter
expected is called the innovation:

$$
\text{innovation} = z_{\text{actual}} - z_{\text{expected}}
$$

Using the measurement model directly:

$$
\text{innovation} =
z_{\text{actual}} - h(\text{state}_{\text{prior}})
$$

Example:

$$
z_{\text{expected}} =
\begin{bmatrix}
10.0 \\
4.0
\end{bmatrix}
$$

$$
z_{\text{actual}} =
\begin{bmatrix}
10.5 \\
3.8
\end{bmatrix}
$$

$$
\text{innovation} =
\begin{bmatrix}
0.5 \\
-0.2
\end{bmatrix}
$$

The measurement says the robot is `0.5 meters` farther in `x` and `0.2 meters`
lower in `y` than predicted.

### 5. Calculate The Kalman Gain

The Kalman gain decides how much to trust the measurement:

$$K = P_{\text{prior}} H^T (H P_{\text{prior}} H^T + R)^{-1}$$

Meaning:

- If $K$ is high, trust the measurement more.
- If $K$ is low, trust the prediction more.
- If $R$ is large, the sensor is noisy, so the filter trusts it less.
- If $P_{\text{prior}}$ is large, the prediction is uncertain, so the filter trusts the sensor more.

For GPS in the simple robot example:

```text
H =
[1, 0, 0]
[0, 1, 0]
```

This means GPS directly measures `x_position` and `y_position`, but not
`heading`.

### 6. Correct The State

The EKF updates the estimate:

$$
\text{state}_{\text{posterior}} =
\text{state}_{\text{prior}} + K \times \text{innovation}
$$

The filter moves from the prediction toward the measurement. It does not blindly
jump to the measurement unless the measurement is trusted much more than the
prediction.

Even if GPS does not directly measure heading, the heading estimate can still
improve indirectly over time because heading affects future position
predictions.

### 7. Correct The Uncertainty

The EKF updates uncertainty:

$$P_{\text{posterior}} = (I - K H) P_{\text{prior}}$$

After a useful measurement, uncertainty usually becomes smaller.

For GPS, position uncertainty should decrease after an update because GPS gives
an absolute position measurement.

## Where The Posterior Values Go

`state_posterior` and $P_{\text{posterior}}$ are the outputs of the current
step. They become the inputs to the next step.

```text
previous estimate -> nonlinear prediction -> sensor correction -> posterior
                ^                                                 |
                |_________________________________________________|
```

At the next time step:

$$
\text{state}_{\text{previous}} = \text{state}_{\text{posterior}} \\
P_{\text{previous}} = P_{\text{posterior}}
$$

Then the EKF predicts again:

$$
\text{state}_{\text{prior}} =
f(\text{state}_{\text{previous}}, \text{control}) \\
P_{\text{prior}} = F P_{\text{previous}} F^T + Q
$$

## Normal Kalman Filter Vs EKF

The normal Kalman filter:

```text
Uses a linear model for prediction.
Uses the same linear model to move uncertainty.
```

The Extended Kalman Filter:

```text
Uses a nonlinear model for prediction.
Uses a local linear approximation to move uncertainty.
```

Short version:

```text
Kalman filter: straight-line model.
Extended Kalman Filter: curved model plus local straight-line approximation.
```

## Example: Mobile Robot SLAM With Lidar And Wheel Encoders

Imagine a differential-drive mobile robot doing SLAM.

SLAM means:

```text
Simultaneous Localization And Mapping
```

In simple words, the robot is trying to answer two questions at the same time:

```text
Where am I?
What does the map around me look like?
```

For this simple example, only estimate the robot pose:

$$
\text{state} =
\begin{bmatrix}
x \\
y \\
\theta
\end{bmatrix}
$$

Meaning:

- $x$ is the robot position in the map's horizontal direction.
- $y$ is the robot position in the map's vertical direction.
- $\theta$ is the robot heading angle.

### Motion Model From Wheel Encoders

Wheel encoders tell the robot how much each wheel moved.

For a differential-drive robot:

```text
d_left = distance moved by the left wheel
d_right = distance moved by the right wheel
L = distance between the wheels
```

The robot can estimate:

$$
d = \frac{d_{\text{right}} + d_{\text{left}}}{2}
$$

$$
\Delta\theta =
\frac{d_{\text{right}} - d_{\text{left}}}{L}
$$

Here:

- $d$ is the approximate forward distance.
- $\Delta\theta$ is the change in heading.
- $L$ is the wheel base.

The motion model is:

$$
x_{\text{next}} = x + d \cos(\theta)
$$

$$
y_{\text{next}} = y + d \sin(\theta)
$$

$$
\theta_{\text{next}} = \theta + \Delta\theta
$$

In vector form:

$$
\text{state}_{\text{next}} =
\begin{bmatrix}
x + d \cos(\theta) \\
y + d \sin(\theta) \\
\theta + \Delta\theta
\end{bmatrix}
$$

This motion model is nonlinear because $\theta$ is inside:

```text
cos(theta)
sin(theta)
```

So the EKF prediction step uses this nonlinear motion model, then uses the
motion Jacobian to update uncertainty.

### Sensor Model From Lidar

The lidar does not directly measure:

$$
\begin{bmatrix}
x \\
y \\
\theta
\end{bmatrix}
$$

Instead, lidar measures distances to objects around the robot.

For one lidar beam:

```text
r_i = measured distance from the lidar
alpha_i = beam angle relative to the robot
```

If the robot heading is $\theta$, then the beam points in this map direction:

$$
\theta + \alpha_i
$$

The detected point can be projected into map coordinates:

$$
x_{\text{hit}} = x + r_i \cos(\theta + \alpha_i)
$$

$$
y_{\text{hit}} = y + r_i \sin(\theta + \alpha_i)
$$

In vector form:

$$
\begin{bmatrix}
x_{\text{hit}} \\
y_{\text{hit}}
\end{bmatrix}
=
\begin{bmatrix}
x + r_i \cos(\theta + \alpha_i) \\
y + r_i \sin(\theta + \alpha_i)
\end{bmatrix}
$$

This lidar relationship is nonlinear because $\theta$ is inside `cos()` and
`sin()`.

For SLAM, the idea is usually:

```text
Use wheel encoders to predict where the robot moved.
Use lidar to check whether that pose agrees with the map.
Correct x, y, and theta based on the mismatch.
```

Conceptually:

$$
z_{\text{expected}} = h(x, y, \theta, \text{map})
$$

$$
\text{innovation} =
z_{\text{actual lidar scan}} - z_{\text{expected lidar scan}}
$$

In beginner terms:

```text
The wheel encoders say: "I think the robot moved here."
The lidar says: "From here, the walls and objects should look like this."
If the real scan does not match the expected scan, correct the pose.
```

For this example:

```text
state: [x, y, theta]
control input: wheel encoder movement
motion model: nonlinear
sensor measurement: lidar ranges or scan-match pose correction
lidar sensor model: nonlinear
```

## When EKF Works Well

An EKF works well when:

- The nonlinear model is smooth.
- The estimate starts reasonably close to the true state.
- The time step is small enough that local linearization is accurate.
- The noise assumptions for $Q$ and $R$ are reasonable.
- The Jacobians $F$ and $H$ are correct.

## When EKF Can Fail

An EKF can perform poorly when:

- The initial estimate is very wrong.
- The robot moves or turns too much between updates.
- The nonlinear model is a bad description of the real system.
- The sensor noise is much larger or smaller than the filter assumes.
- The Jacobian has mistakes.

A wrong Jacobian is especially dangerous because the EKF may become too
confident in a bad estimate.

## Same Pattern Every Time

Plain-text version:

```text
Prediction:
```

$$
\text{state}_{\text{prior}} =
f(\text{state}_{\text{previous}}, \text{control}) \\
P_{\text{prior}} = F P_{\text{previous}} F^T + Q
$$

```text
Measurement difference:
```

$$
z_{\text{expected}} = h(\text{state}_{\text{prior}}) \\
\text{innovation} = z_{\text{actual}} - z_{\text{expected}}
$$

```text
Kalman gain:
```

$$K = P_{\text{prior}} H^T (H P_{\text{prior}} H^T + R)^{-1}$$

```text
Correction:
```

$$
\text{state}_{\text{posterior}} =
\text{state}_{\text{prior}} + K \times \text{innovation} \\
P_{\text{posterior}} = (I - K H) P_{\text{prior}}
$$

The structure stays the same:

```text
Use a nonlinear model to predict.
Use Jacobians to handle uncertainty.
Use a sensor measurement to correct.
Use uncertainty to decide how much to trust each part.
```

## Key Idea

A practical way to think about an Extended Kalman Filter is:

> It is a Kalman filter that can handle curved models by pretending the curve is locally straight.

The EKF does not remove the nonlinear problem. It manages it one small local
approximation at a time.

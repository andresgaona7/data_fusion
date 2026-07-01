# EKF Library Options

This page lists practical ways to implement an Extended Kalman Filter when you
want to move beyond the hand-written NumPy implementation in this repository.

The short version:

```text
Learn the EKF by writing it yourself first.
Use a library when you want less boilerplate, ROS integration, or production
robotics tooling.
```

## Recommended Path

1. Start with the custom NumPy EKF in this repository.
2. Use FilterPy when you want a lighter Python shortcut.
3. Use `mherb/kalman` when you want a clean C++ EKF/UKF library.
4. Use `robot_localization` when the robot already runs ROS.
5. Look at GTSAM when the problem becomes SLAM, smoothing, or factor-graph
   optimization.

## Option 1: Custom NumPy EKF

Best for learning and debugging.

This repository already has the important parts:

- nonlinear motion model
- prediction step
- GPS and compass correction steps
- Jacobians
- `Q`, `R`, and `P` tuning
- angle wrapping
- residuals and gating
- deterministic tests

The advantage is that every EKF decision is visible. You can inspect exactly
where prediction happens, where the measurement correction happens, and why the
filter becomes overconfident or unstable.

Use this when:

- you are learning EKF fundamentals
- you want to explain every equation
- you need to debug bad tuning
- you want full control over the state vector and sensor models

Avoid this when:

- the project needs mature ROS integration
- you need many production-ready sensor-message adapters
- you want a general tracking framework

## Option 2: FilterPy

Best Python shortcut.

FilterPy provides an `ExtendedKalmanFilter` class. It handles much of the EKF
boilerplate, but you still provide the system-specific pieces:

- state transition behavior
- measurement function
- measurement Jacobian
- process noise
- measurement noise

Project page:

```text
https://filterpy.readthedocs.io/en/latest/kalman/ExtendedKalmanFilter.html
```

Use this when:

- you want Python
- you want less matrix boilerplate
- you still want to understand and control the model
- you are prototyping before a C++ or ROS version

Avoid this when:

- you want the library to design the model for you
- you need production ROS integration
- you need high-performance embedded C++

## Option 3: Stone Soup

Best Python tracking framework.

Stone Soup is more complete than FilterPy. It is useful when the project looks
like a tracking pipeline with targets, sensors, detections, predictors,
updaters, and multiple filter types.

Project page:

```text
https://stonesoup.readthedocs.io/
```

Use this when:

- you want to compare EKF, UKF, and other tracking methods
- your problem is closer to target tracking than simple robot localization
- you want a structured framework around the filter

Avoid this when:

- you only need a small EKF
- you want minimal dependencies
- you are still learning the basic EKF equations

## Option 4: mherb/kalman

Best general C++ EKF learning library.

`mherb/kalman` is a header-only C++11 library based on Eigen. It supports
Kalman filters, Extended Kalman Filters, Unscented Kalman Filters, and
square-root variants.

Project page:

```text
https://github.com/mherb/kalman
```

Use this when:

- you want C++
- you already use Eigen
- you want reusable EKF and UKF building blocks
- you want something cleaner than writing all the matrix plumbing yourself

Avoid this when:

- you need ROS message integration out of the box
- you need an ultra-small embedded implementation
- your problem is better expressed as a factor graph

## Option 5: TinyEKF

Best small embedded C/C++ option.

TinyEKF is designed to be lightweight. It is useful when the goal is a small EKF
that can run in constrained environments.

Project page:

```text
https://github.com/simondlevy/TinyEKF
```

Use this when:

- you care about small code size
- you are targeting embedded C or C++
- static memory allocation matters
- the state and measurement sizes are modest

Avoid this when:

- you want a full robotics framework
- you need complex sensor-message handling
- you want the most comfortable learning API

## Option 6: ROS `robot_localization`

Best real robot integration option.

`robot_localization` is a ROS package for nonlinear state estimation. It is the
right choice when the main problem is fusing robot messages such as wheel
odometry, IMU, GPS, and pose estimates in a ROS system.

Project page:

```text
https://github.com/cra-ros-pkg/robot_localization
```

Use this when:

- the robot already runs ROS or ROS 2
- sensors publish standard ROS messages
- you need a practical localization node
- you care more about integration than writing EKF equations manually

Avoid this when:

- you are trying to learn EKF internals
- you are not using ROS
- you need a standalone C++ library outside the ROS ecosystem

## Option 7: GTSAM

Best advanced state-estimation option.

GTSAM is not the easiest way to start with EKFs. It is better for factor graphs,
SLAM, smoothing, and optimization over a whole trajectory.

Project page:

```text
https://github.com/borglab/gtsam
```

Use this when:

- the problem becomes SLAM
- you need optimization over many poses
- you want factor graphs instead of only recursive filtering
- you need a serious robotics and perception estimation library

Avoid this when:

- you only need a simple EKF
- you want the shortest path to a working filter
- the project is still at the beginner EKF stage

## Quick Choice Table

| Goal | Recommended option |
| --- | --- |
| Learn EKF deeply | Custom NumPy EKF |
| Fast Python prototype | FilterPy |
| Python tracking framework | Stone Soup |
| General C++ EKF/UKF | `mherb/kalman` |
| Small embedded C/C++ EKF | TinyEKF |
| ROS robot localization | `robot_localization` |
| SLAM or factor graphs | GTSAM |

## Practical Recommendation For This Repository

For this course, the best next step is:

```text
Keep the custom NumPy EKF as the reference implementation.
Then rebuild the same Week 10 or Week 12 scenario with FilterPy.
After that, port the same model to C++ with mherb/kalman.
```

That path keeps the learning sequence clean:

1. Understand the EKF by controlling every equation.
2. Reduce boilerplate in Python.
3. Move the same model into C++.
4. Use ROS only when there is an actual robot integration target.

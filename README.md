# Sensor Fusion Exercises

This workspace implements the exercises in
[`learning_plan/README.md`](learning_plan/README.md).

## Setup

Create a local environment with Python 3.13 and install the dependencies:

```bash
python3.13 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

## Week 1

All Week 1 material is grouped in [`week_01/`](week_01/). Run the baseline
sensor-noise experiment:

```bash
.venv/bin/python -m week_01.sensor_noise
```

The program prints measurement metrics and saves a plot to
`week_01/artifacts/sensor_noise.png`.

Run the tests:

```bash
.venv/bin/python -m pytest
```

Use [`week_01/README.md`](week_01/README.md) to record predictions,
observations, and explanations. The implementation and tests are in the same
folder:

```text
week_01/
├── README.md
├── __init__.py
├── sensor_noise.py
├── test_sensor_noise.py
└── artifacts/
    └── sensor_noise.png
```

## Week 2

Week 2 covers moving-average and exponential filtering plus variance-weighted
fusion of two sensors:

```bash
.venv/bin/python -m week_02.filtering_and_fusion
```

Read and complete [`week_02/README.md`](week_02/README.md). Its generated plots
are saved under `week_02/artifacts/`.

## Week 3

Week 3 introduces state, motion models, and dead reckoning from velocity and
acceleration:

```bash
.venv/bin/python -m week_03.state_estimation
```

Read and complete [`week_03/README.md`](week_03/README.md). Its generated plots
are saved under `week_03/artifacts/`.

## Week 4

Week 4 introduces uncertainty propagation and complementary filtering with fast
relative velocity and slow absolute position measurements:

```bash
.venv/bin/python -m week_04.complementary_filter
```

Read and complete [`week_04/README.md`](week_04/README.md). Its generated plots
are saved under `week_04/artifacts/`.

## Week 5

Week 5 implements a scalar Kalman filter with prediction, innovation,
correction, Kalman gain, and explicit `Q`, `R`, and `P` tuning:

```bash
.venv/bin/python -m week_05.scalar_kalman
```

Read and complete [`week_05/README.md`](week_05/README.md). Its generated plots
are saved under `week_05/artifacts/`.

## Week 6

Week 6 implements a matrix Kalman filter for a `[position, velocity]` state and
fuses velocity odometry with GPS-like position measurements:

```bash
.venv/bin/python -m week_06.matrix_kalman
```

Read and complete [`week_06/README.md`](week_06/README.md). Its generated plots
are saved under `week_06/artifacts/`.

## Week 7

Week 7 introduces 2D coordinate frames, angle wrapping, and differential-drive
robot motion for `[x, y, heading]`:

```bash
.venv/bin/python -m week_07.robot_motion
```

Read and complete [`week_07/README.md`](week_07/README.md). Its generated plots
are saved under `week_07/artifacts/`.

## Week 8

Week 8 simulates asynchronous 2D robot sensors: wheel encoders, gyroscope,
compass, and GPS. Each sensor has its own noise, bias, covariance, and update
rate:

```bash
.venv/bin/python -m week_08.sensor_simulation
```

Read and complete [`week_08/README.md`](week_08/README.md). Its generated plots
are saved under `week_08/artifacts/`.

## Week 9

Week 9 introduces Extended Kalman Filter foundations: nonlinear 2D robot
prediction, analytical and numerical Jacobian checks, covariance propagation,
and GPS position updates:

```bash
.venv/bin/python -m week_09.ekf_foundations
```

Read and complete [`week_09/README.md`](week_09/README.md). Its generated plots
are saved under `week_09/artifacts/`.

## Week 10

Week 10 implements a multi-sensor Extended Kalman Filter that processes
asynchronous encoder, gyroscope, compass, and GPS measurements in timestamp
order:

```bash
.venv/bin/python -m week_10.multi_sensor_ekf
```

Read and complete [`week_10/README.md`](week_10/README.md). Its generated plots
are saved under `week_10/artifacts/`.

## Week 11

Week 11 adds robust fusion behavior to the multi-sensor EKF: innovation
logging, normalized innovation squared gating, missing measurements, delayed
measurements, and corrupted GPS outliers:

```bash
.venv/bin/python -m week_11.robust_fusion
```

Read and complete [`week_11/README.md`](week_11/README.md). Its generated plots
are saved under `week_11/artifacts/`.

## Week 12

Week 12 combines the asynchronous simulator, multi-sensor EKF, robust gating,
dropout handling, metrics, and visualization into a final sensor fusion system:

```bash
.venv/bin/python -m week_12.final_sensor_fusion_system
```

Read and complete [`week_12/README.md`](week_12/README.md). Its generated plots
are saved under `week_12/artifacts/`.

## Week 13

Week 13 is an optional documentation-only ROS integration lesson. It explains
how the custom EKF pipeline maps to the `robot_localization` package, including
local and global EKF nodes, GPS conversion with `navsat_transform_node`, sample
ROS 2 YAML configs, and a sample launch file:

```text
week_13/
├── README.md
├── config/
│   ├── ekf_map.yaml
│   ├── ekf_odom.yaml
│   └── navsat_transform.yaml
└── launch/
    └── robot_localization_pipeline.launch.py
```

Read [`week_13/README.md`](week_13/README.md) to understand the intended
pipeline. No ROS commands are run in this repository.

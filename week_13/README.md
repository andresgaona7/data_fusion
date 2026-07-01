# Week 13: ROS `robot_localization` Pipeline

## Goals

- [ ] Understand how the custom EKF from Weeks 10-12 maps onto a ROS
      `robot_localization` deployment.
- [ ] Design a two-filter localization pipeline for a 2D mobile robot.
- [ ] Configure local odometry fusion without GPS in the `odom` frame.
- [ ] Configure GPS-assisted global localization in the `map` frame.
- [ ] Learn which ROS topics, frames, covariances, and transforms must exist
      before running the stack.
- [ ] Review sample launch and parameter files without running ROS locally.

## Why This Is A Documentation-Only Week

This computer does not have ROS installed, so this week does not include a
Python module, generated plot, or automated test. The goal is to understand how
the same EKF ideas from this repository would be deployed with the
`robot_localization` ROS package.

The sample files in this folder are meant to be copied into a ROS 2 package
later:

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

Do not treat the sample values as final tuning. They show the pipeline shape,
topic names, frame names, and configuration style.

## Core Ideas

In Weeks 10-12, this repository used a custom EKF with a small state:

```text
state = [x, y, heading]
```

The ROS `robot_localization` package uses a larger 3D state internally. Its
sensor configuration arrays follow this order:

```text
[x, y, z,
 roll, pitch, yaw,
 vx, vy, vz,
 vroll, vpitch, vyaw,
 ax, ay, az]
```

For a ground robot, we usually enable `two_d_mode: true`. That keeps the filter
focused on planar motion by ignoring or constraining 3D variables such as `z`,
`roll`, and `pitch`.

The most common robust setup is two EKFs:

1. **Local EKF:** fuses wheel odometry and IMU data in the `odom` frame.
2. **Global EKF:** fuses the local odometry output plus GPS-derived odometry in
   the `map` frame.

This split is useful because local odometry should be smooth and continuous,
while GPS can jump when its global correction changes.

## Frame Strategy

Use these frames:

```text
map -> odom -> base_link
```

Meaning:

- `base_link` is the robot body frame.
- `odom` is a locally smooth frame produced by dead reckoning and local sensor
  fusion.
- `map` is the globally corrected frame that can use GPS.

Practical rule:

```text
Local EKF publishes odom -> base_link.
Global EKF publishes map -> odom.
```

That lets the robot move smoothly in `odom` while still receiving long-term
global correction through `map`.

## Sensor Pipeline

The intended pipeline is:

```text
wheel encoders
  -> /wheel/odom
  -> ekf_odom_node

IMU gyro/acceleration
  -> /imu/data
  -> ekf_odom_node

GPS fix + IMU heading + local odometry
  -> navsat_transform_node
  -> /odometry/gps
  -> ekf_map_node

ekf_odom_node output + GPS odometry
  -> ekf_map_node
  -> global estimate
```

In ROS topic form:

```text
/wheel/odom          nav_msgs/Odometry
/imu/data            sensor_msgs/Imu
/gps/fix             sensor_msgs/NavSatFix
/odometry/filtered   nav_msgs/Odometry from the local EKF
/odometry/gps        nav_msgs/Odometry from navsat_transform_node
/odometry/global     nav_msgs/Odometry from the global EKF
```

## How This Maps To The Custom EKF

| This repository | `robot_localization` equivalent |
| --- | --- |
| wheel encoder prediction | `/wheel/odom` input |
| gyro yaw-rate input | `/imu/data` angular velocity |
| compass heading correction | IMU orientation or external yaw source |
| GPS `[x, y]` update | `/odometry/gps` after `navsat_transform_node` |
| `Q` process noise | `process_noise_covariance` |
| `R` measurement noise | covariance fields inside sensor messages |
| state covariance `P` | `initial_estimate_covariance` and live filter covariance |
| innovation gate | rejection thresholds such as pose/twist rejection settings |

The biggest mindset shift is that `robot_localization` reads covariances from
ROS messages. If the sensor messages publish unrealistic covariances, the EKF
will trust the wrong source.

## Step 1: Confirm Sensor Messages

Before tuning the EKF, make sure the robot publishes these messages.

Wheel odometry:

```text
topic: /wheel/odom
type: nav_msgs/Odometry
must include:
  header.stamp
  header.frame_id = odom
  child_frame_id = base_link
  twist.twist.linear.x
  twist.twist.angular.z
  twist.covariance
```

IMU:

```text
topic: /imu/data
type: sensor_msgs/Imu
must include:
  header.stamp
  header.frame_id = imu_link
  angular_velocity.z
  angular_velocity_covariance
  orientation, if using IMU yaw
  orientation_covariance, if using IMU yaw
```

GPS:

```text
topic: /gps/fix
type: sensor_msgs/NavSatFix
must include:
  header.stamp
  latitude
  longitude
  altitude
  position_covariance
  position_covariance_type
```

Transforms:

```text
base_link -> imu_link
base_link -> gps_link
```

These can come from URDF, `robot_state_publisher`, or static transform
publishers.

## Step 2: Start With Local Odometry Only

First run only the local EKF conceptually:

```text
/wheel/odom + /imu/data -> ekf_odom_node -> /odometry/filtered
```

Use this config:

```text
week_13/config/ekf_odom.yaml
```

The local EKF should be smooth. It should not include GPS. If GPS is added here,
the `odom` frame can jump, which is bad for local planning and control.

## Step 3: Add GPS Conversion

GPS is not directly an `x, y` measurement. It arrives as latitude, longitude,
and altitude. `navsat_transform_node` converts it into an odometry message that
can be fused:

```text
/gps/fix + /imu/data + /odometry/filtered
  -> navsat_transform_node
  -> /odometry/gps
```

Use this config:

```text
week_13/config/navsat_transform.yaml
```

The conversion needs orientation information because latitude and longitude
must be aligned with the robot's world frame.

## Step 4: Add The Global EKF

The global EKF consumes:

```text
/odometry/filtered
/odometry/gps
/imu/data
```

and produces:

```text
/odometry/global
```

Use this config:

```text
week_13/config/ekf_map.yaml
```

This filter uses `world_frame: map`, so it can absorb global GPS corrections
without making the local `odom` estimate jump.

## Step 5: Launch The Pipeline

The sample launch file is:

```text
week_13/launch/robot_localization_pipeline.launch.py
```

In a real ROS 2 workspace, this file would live inside a package, for example:

```text
my_robot_localization/
├── config/
│   ├── ekf_map.yaml
│   ├── ekf_odom.yaml
│   └── navsat_transform.yaml
└── launch/
    └── robot_localization_pipeline.launch.py
```

Then the intended command would be:

```bash
ros2 launch my_robot_localization robot_localization_pipeline.launch.py
```

Do not run this command in this repository. It is shown only to explain the
deployment shape.

## Step 6: Debug In This Order

When this pipeline is moved to a ROS computer, debug it in this order:

1. Check that every sensor topic exists.
2. Check that every message has realistic timestamps.
3. Check that every message has nonzero covariance.
4. Check `base_link`, `imu_link`, and `gps_link` transforms.
5. Run the local EKF without GPS.
6. Verify `/odometry/filtered` is smooth and finite.
7. Start `navsat_transform_node`.
8. Verify `/odometry/gps` exists.
9. Start the global EKF.
10. Verify `map -> odom -> base_link` in TF.

Do not tune noise values until the topics, frames, and timestamps are correct.

## Common Failure Modes

### The Estimate Does Not Move

Likely causes:

- wrong topic name
- disabled variables in the sensor config array
- missing transform
- stale timestamps
- covariance set to invalid values

### The Estimate Jumps

Likely causes:

- GPS fused into the local `odom` filter
- GPS covariance too small
- wrong frame setup
- bad IMU heading used by `navsat_transform_node`

### The Estimate Slowly Drifts

Likely causes:

- no absolute correction
- wheel odometry bias
- yaw-rate bias
- GPS not reaching the global EKF

### The Filter Trusts A Bad Sensor Too Much

Likely causes:

- sensor covariance is too small
- wrong measurement variables enabled
- duplicate information fused as independent data

## What I Would Build First

If I were implementing this on a real robot, I would do it in this order:

1. Publish wheel odometry with reasonable twist covariance.
2. Publish IMU yaw-rate with reasonable angular velocity covariance.
3. Run only `ekf_odom_node`.
4. Plot `/wheel/odom` against `/odometry/filtered`.
5. Add IMU orientation only if the heading estimate is reliable.
6. Add GPS through `navsat_transform_node`.
7. Run `ekf_map_node`.
8. Check the TF tree.
9. Tune covariances based on observed error, not guesses.
10. Add rejection thresholds after the basic estimate is stable.

## Completion Checklist

- [ ] I can explain the difference between the `odom` and `map` filters.
- [ ] I can explain why GPS should not usually be fused into the local odom
      filter.
- [ ] I can read a `robot_localization` sensor config array.
- [ ] I can map `Q`, `R`, and `P` from the custom EKF to ROS configuration and
      message fields.
- [ ] I can explain why transforms and timestamps must be correct before
      tuning noise values.
- [ ] I can describe the full pipeline from wheel odometry, IMU, and GPS to
      `/odometry/global`.

## References

- `robot_localization` package:
  `https://github.com/cra-ros-pkg/robot_localization`
- `robot_localization` documentation:
  `https://docs.ros.org/en/noetic/api/robot_localization/html/index.html`

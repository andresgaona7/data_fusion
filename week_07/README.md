# Week 7: Two-Dimensional Robot Motion

## Goals

- Learn global, robot, and sensor coordinate frames.
- Understand 2D rotations and frame transforms.
- Correctly wrap angles around `-pi` and `pi`.
- Simulate a robot state `[x, y, heading]`.
- Implement straight, curved, and turning-in-place differential-drive motion.
- Plot trajectories and robot orientations.

## Core Ideas

### State

The 2D robot pose is:

```text
state = [x, y, heading]
```

- `x` and `y` are position in the global frame.
- `heading` is the robot's yaw angle in the global frame.

### Coordinate Frames

The **global frame** is fixed in the world. The **robot frame** moves and
rotates with the robot:

- Robot-frame `x` points forward.
- Robot-frame `y` points left.

To transform a point from robot frame to global frame:

```text
point_global = R(heading) * point_robot + [x, y]
```

To transform from global frame back to robot frame:

```text
point_robot = R(heading).T * (point_global - [x, y])
```

Frame mistakes cause fusion failures because measurements get interpreted in
the wrong coordinate system.

### Angle Wrapping

Angles repeat every `2*pi`. This lesson wraps headings to:

```text
[-pi, pi)
```

Wrapping avoids false jumps such as treating `pi` and `-pi` as very different
directions.

### Differential-Drive Kinematics

Given left and right wheel speeds:

```text
forward_velocity = (right + left) / 2
yaw_rate = (right - left) / wheel_base
```

- Equal wheel speeds: straight-line motion.
- Different wheel speeds with same sign: curved motion.
- Equal and opposite wheel speeds: turn in place.

## Before Running the Experiment

Write your predictions:

1. What should happen when both wheels have the same speed?

   The mobile robot should move straight ahead.

2. What should happen when the right wheel is faster than the left wheel?

   The mobile robot should move forward while curving to the left.

3. What should happen when the wheels have equal and opposite speeds?

   The mobile robot should rotate in place.

4. Why do we need angle wrapping?

   To avoid abrupt jumps between values that are numerically different but physically represent the same direction.

5. Why can coordinate-frame mistakes break sensor fusion?

   If sensors use the wrong coordinate frames, their measurements are not describing the same physical location or direction.

## Baseline Experiment

```bash
.venv/bin/python -m week_07.robot_motion
```

The plot is saved to `week_07/artifacts/robot_motion.png`.

Record:

- Scenario: mixed
- Samples: 901
- Path length: 9.825 m
- Final pose: x=0.422 m, y=-0.468 m, heading=3.101 rad

Explain:

- Which parts of the path are straight, curved, and turning in place?

  The first segment is straight because both wheels have the same speed. The second segment curves because the right wheel is faster than the left wheel. The third segment rotates in place because the wheels have equal and opposite speeds. The fourth segment curves in the opposite direction because the left wheel is faster than the right wheel. The final segment is straight again because both wheels return to the same speed.

- How do the wheel-speed commands explain the trajectory shape?

  The shape follows directly from the left and right wheel speeds. When the wheel speeds are equal, the robot moves straight. When the wheel speeds are different but have the same sign, the robot follows an arc. When the wheel speeds are equal in magnitude but opposite in sign, the forward velocity is zero and the robot rotates in place.

- Where do you see heading wrapping?

  Heading wrapping appears when the heading crosses the `+pi` boundary and jumps back near `-pi`. The physical direction is continuous, but the plotted angle is wrapped into the `[-pi, pi)` range.

## Controlled Experiments

### Straight Line

```bash
.venv/bin/python -m week_07.robot_motion \
  --scenario straight \
  --output week_07/artifacts/straight.png
```

- Prediction: The robot should move straight.
- Observation: The robot moves in a straight line. The heading and wheel velocities stay constant.
- Explanation: The direction remains straight because both wheels have the same speed.

### Curved Motion

```bash
.venv/bin/python -m week_07.robot_motion \
  --scenario circle \
  --output week_07/artifacts/circle.png
```

- Prediction: The robot should follow a circular arc.
- Observation: The robot follows a circular path. The heading graph shows angle wrapping, and the wheel speeds are different but have the same sign.
- Explanation: Since the wheel velocities are different in value but point in the same direction, the robot has both forward velocity and yaw rate, so it moves along a curve.

### Turn In Place

```bash
.venv/bin/python -m week_07.robot_motion \
  --scenario turn-in-place \
  --output week_07/artifacts/turn_in_place.png
```

- Prediction: The robot should rotate in place.
- Observation: The robot rotates in the same place. The starting and ending positions are almost the same, while the heading changes and wraps. The left and right wheel speeds have the same magnitude but opposite signs.
- Explanation: Since the wheel speeds are equal in magnitude but opposite in direction, the forward velocity is zero and the robot rotates around its center.

### Smaller Time Step

```bash
.venv/bin/python -m week_07.robot_motion \
  --dt 0.005 \
  --output week_07/artifacts/smaller_dt.png
```

- Prediction: The trajectory should look almost the same, but the simulation should use more samples.
- Observation: The plotted path looks almost unchanged.
- Explanation: A smaller time step improves the numerical resolution, but this simulation already uses exact integration for each constant wheel-speed command, so the visible trajectory does not change much.

## Explain What You Learned

1. What does `[x, y, heading]` represent?

   It represents the robot pose. `x` and `y` give the robot position in global coordinates, and `heading` gives the robot orientation in the global frame.

2. What is the difference between the global frame and robot frame?

   The global frame is fixed in the world. The robot frame moves and rotates with the robot, so its forward direction is always the robot's local `x` direction.

3. What does a rotation matrix do?

   A rotation matrix rotates vectors or points between coordinate frames while preserving distances and angles.

4. Why do robot-to-global and global-to-robot transforms need both rotation and
   translation?

   Because the frames can have different origins and different orientations. Translation handles the origin shift, and rotation handles the orientation difference.

5. Why is angle wrapping needed?

   Because angles repeat every full rotation. Wrapping keeps equivalent angles in a standard range, which prevents artificial jumps such as treating `pi` and `-pi` as very different directions.

6. How do wheel speeds determine forward velocity and yaw rate?

   ```text
   forward_velocity = (right + left) / 2
   yaw_rate = (right - left) / wheel_base
   ```

7. Why does equal wheel speed create straight motion?

   Because equal wheel speeds create forward velocity but no yaw rate, so the robot translates without changing heading.

8. Why do equal and opposite wheel speeds create turning in place?

   Because the wheel motions cancel the forward velocity but create yaw rate, so the robot rotates around the midpoint between the wheels.

9. Why can coordinate-frame mistakes cause fusion failures?

   Because sensor measurements must describe the same physical state in compatible coordinates. If one measurement is interpreted in the wrong frame, the filter can combine inconsistent positions, directions, or uncertainties.

## Completion Checklist

- [x] I can explain global and robot coordinate frames.
- [x] I can transform points between robot and global frames.
- [x] I can wrap angles correctly around `-pi` and `pi`.
- [x] I simulated a robot state `[x, y, heading]`.
- [x] I verified straight-line, curved, and turning-in-place trajectories.
- [x] I can explain why coordinate-frame mistakes cause fusion failures.

# 12-Week Sensor Fusion Learning Plan

## Goal

Build a practical medium-to-high-level understanding of sensor fusion for
mobile robots using Python and simulation.

By the end of this plan, you should be able to:

- [ ] Explain what sensor fusion is, why it is useful, and when to use it.
- [ ] Characterize sensor noise, bias, drift, uncertainty, and update rate.
- [ ] Select sensors based on their strengths and failure modes.
- [ ] Choose between simple filtering, a complementary filter, a Kalman filter,
      and an Extended Kalman Filter.
- [ ] Implement and tune Kalman and Extended Kalman Filters.
- [ ] Diagnose drift, divergence, timing errors, outliers, and inconsistent
      uncertainty.
- [ ] Explain each model, matrix, assumption, and tuning choice in your own
      words.

## Learning Method

Use this cycle for every topic:

1. **Predict:** Write down what you expect before running the code.
2. **Implement:** Build the smallest working version yourself.
3. **Visualize:** Plot measurements, estimates, uncertainty, and errors.
4. **Break:** Introduce noise, bias, outliers, delays, and bad parameters.
5. **Explain:** Record what happened, why it happened, and when the method is
   appropriate.

Avoid treating a successful plot as proof of understanding. Each experiment
must answer:

- [ ] What problem does this method solve?
- [ ] Why does it work?
- [ ] What assumptions does it make?
- [ ] When should it be used?
- [ ] How does it fail?
- [ ] What method could be used instead?

## Weekly Schedule

Plan for approximately 10 hours each week:

- [ ] 2 hours: theory and mathematics
- [ ] 4 hours: guided implementation
- [ ] 2 hours: experiments and failure analysis
- [ ] 2 hours: project work, testing, and written explanations

## Learning Stages

### Week 1: Sensors, Measurements, and Noise

#### Concepts

- [x] Understand ground truth, measurements, and estimates.
- [x] Learn the difference between accuracy, precision, and resolution.
- [x] Study random noise, bias, drift, outliers, and sampling rate.
- [x] Learn mean, variance, standard deviation, and RMSE through code.

#### Implementation

- [x] Simulate one-dimensional robot motion.
- [x] Generate noisy position measurements.
- [x] Add configurable bias, drift, and outliers.
- [x] Plot ground truth, measurements, and measurement errors.
- [x] Calculate and report RMSE.

#### Completion Check

- [x] Explain why collecting more measurements does not remove sensor bias.
- [x] Explain how noise differs from drift.
- [x] Predict how changing the sampling rate affects the data.

### Week 2: Basic Filtering and Weighted Fusion

#### Concepts

- [x] Understand Gaussian distributions and measurement uncertainty.
- [x] Learn why lower-variance measurements receive more trust.
- [x] Distinguish smoothing from sensor fusion.

#### Implementation

- [x] Implement a moving-average filter.
- [x] Implement an exponential low-pass filter.
- [x] Simulate two position sensors with different noise levels.
- [x] Implement variance-weighted measurement fusion.
- [x] Compare raw, filtered, and fused estimates.

#### Mini Project

- [x] Fuse two simulated position sensors based on their uncertainty.
- [x] Test equal, underestimated, and overestimated sensor variances.
- [x] Document the noise-versus-delay tradeoff.

### Week 3: State Estimation and Motion Models

#### Concepts

- [x] Define state, control input, measurement, process model, and observation
      model.
- [x] Learn vectors and matrices as representations of robot state.
- [x] Understand dead reckoning and accumulated error.

#### Implementation

- [x] Estimate position by integrating velocity.
- [x] Estimate velocity and position from acceleration.
- [x] Compare constant-position and constant-velocity motion models.
- [x] Visualize how small sensor errors accumulate over time.

#### Completion Check

- [x] Explain why dead reckoning drifts.
- [x] Identify which state variables are directly measured and which are
      inferred.
- [x] Describe what information a motion model contributes.

### Week 4: Uncertainty Propagation and Complementary Filtering

#### Concepts

- [x] Understand covariance as uncertainty and correlation.
- [x] Learn how uncertainty grows during prediction.
- [x] Study fast relative sensors versus slow absolute sensors.
- [x] Understand latency, synchronization, and calibration.

#### Implementation

- [x] Propagate uncertainty through a simple motion model.
- [x] Implement a complementary filter.
- [x] Combine a fast drifting sensor with a slow absolute sensor.
- [x] Simulate sensors operating at different update rates.
- [x] Test timestamp offsets and calibration errors.

#### Mini Project

- [x] Estimate a changing state using fast relative measurements and slow
      absolute corrections.
- [x] Explain how the complementary-filter weight changes behavior.

### Week 5: Scalar Kalman Filter

#### Concepts

- [x] Understand prediction, innovation, correction, and Kalman gain.
- [x] Relate the Kalman gain to process and measurement uncertainty.
- [x] Understand the roles of `Q`, `R`, and `P`.

#### Implementation

- [x] Implement a scalar Kalman filter without a filtering library.
- [x] Plot prior estimate, measurement, posterior estimate, and uncertainty.
- [x] Change `Q`, `R`, and initial `P` independently.
- [x] Verify that noisier measurements receive less trust.

#### Completion Check

- [x] Explain every equation in plain language.
- [x] Predict the effect of increasing `Q` or `R`.
- [x] Explain why a Kalman filter is more than a low-pass filter.

### Week 6: Matrix Kalman Filter

#### Concepts

- [x] Represent position and velocity in one state vector.
- [x] Learn state-transition, control, observation, and covariance matrices.
- [x] Understand observability at an intuitive level.

#### Implementation

- [x] Implement a position-velocity Kalman filter using NumPy.
- [x] Fuse velocity or odometry with absolute position measurements.
- [x] Test measurement dropout and measurement-noise tuning.
- [x] Add outliers and process-noise tuning.
- [x] Write numerical tests for each filter step.

#### Mini Project

- [x] Fuse simulated wheel odometry with GPS-like position measurements.
- [x] Compare fused estimation against odometry-only estimation.
- [x] Document the tuning process and observed failure modes.

### Week 7: Two-Dimensional Robot Motion

#### Concepts

- [x] Learn global, robot, and sensor coordinate frames.
- [x] Understand angles, rotation matrices, and angle wrapping.
- [x] Study differential-drive robot kinematics.

#### Implementation

- [x] Simulate a robot state `[x, y, heading]`.
- [x] Implement straight and curved differential-drive motion.
- [x] Transform points between robot and global frames.
- [x] Correctly wrap headings around `-pi` and `pi`.
- [x] Plot robot trajectories and orientations.

#### Completion Check

- [x] Explain why coordinate-frame mistakes cause fusion failures.
- [x] Verify straight-line, circular, and turning-in-place trajectories.

### Week 8: Two-Dimensional Sensor Simulation

#### Concepts

- [ ] Understand encoder, gyroscope, compass, and GPS measurement models.
- [ ] Study asynchronous event-driven sensor processing.
- [ ] Learn the difference between sensor rate, latency, and timestamp error.

#### Implementation

- [ ] Simulate wheel encoders.
- [ ] Simulate gyroscope yaw-rate measurements.
- [ ] Simulate compass heading and GPS position.
- [ ] Give each sensor independent noise, bias, and update rate.
- [ ] Create a timestamp-ordered measurement stream.

#### Mini Project

- [ ] Build a complete 2D robot and sensor simulator.
- [ ] Compare ground truth, dead reckoning, and raw sensor measurements.
- [ ] Confirm deterministic results with a fixed random seed.

### Week 9: Extended Kalman Filter Foundations

#### Concepts

- [ ] Understand why nonlinear models require a different approach.
- [ ] Learn derivatives and Jacobians through numerical examples.
- [ ] Understand local linearization and its limitations.

#### Implementation

- [ ] Compute simple Jacobians by hand and in code.
- [ ] Compare analytical Jacobians with numerical finite differences.
- [ ] Implement the EKF prediction step for `[x, y, heading]`.
- [ ] Add GPS position updates.
- [ ] Plot state uncertainty over the trajectory.

#### Completion Check

- [ ] Explain where linearization occurs.
- [ ] Explain why a correct Jacobian is essential.
- [ ] Identify cases where linearization may be inaccurate.

### Week 10: Multi-Sensor Extended Kalman Filter

#### Concepts

- [x] Understand sequential updates from different sensors.
- [x] Study initialization, covariance tuning, and estimator consistency.
- [x] Learn common causes of EKF divergence.

#### Implementation

- [x] Fuse wheel odometry, yaw rate, compass heading, and GPS position.
- [x] Process measurements at their real simulated timestamps.
- [x] Test multiple trajectories and sensor configurations.
- [x] Test poor initialization and bad covariance values.
- [x] Compare EKF output with dead reckoning and ground truth.

#### Mini Project

- [x] Localize the robot across straight, circular, and mixed trajectories.
- [x] Measure RMSE and maximum error.
- [x] Diagnose at least three intentionally introduced failures.

### Week 11: Robust Fusion and Real Data

#### Concepts

- [x] Understand residuals and innovation covariance.
- [x] Learn innovation-based gating for outlier rejection.
- [x] Study missing, delayed, and corrupted measurements.
- [x] Understand consistency as distinct from accuracy.

#### Implementation

- [x] Add innovation and residual logging.
- [x] Implement outlier rejection using a statistical threshold.
- [x] Handle missing and delayed measurements.
- [x] Add a CSV loader hook for recorded mobile-robot datasets.
- [x] Compare the custom estimator with ungated EKF, dead reckoning, and a NumPy
      reference baseline.

#### Completion Check

- [x] Explain when rejecting a measurement is justified.
- [x] Identify signs of an overconfident estimator.
- [x] Document differences between simulation and real sensor data.

### Week 12: Final Sensor Fusion System

Build an end-to-end application that:

- [ ] Generates or loads timestamped sensor measurements.
- [ ] Processes sensors operating at different rates.
- [ ] Estimates robot position, velocity, and heading.
- [ ] Rejects unreasonable measurements.
- [ ] Handles temporary sensor dropout.
- [ ] Reports RMSE, maximum error, residuals, and runtime.
- [ ] Visualizes ground truth, raw measurements, estimates, errors, and
      uncertainty.
- [ ] Includes automated tests for core models and estimator behavior.
- [ ] Documents all assumptions and tuning parameters.
- [ ] Explains when the estimator works and when it should not be used.

## Suggested Code Structure

```text
data_fusion/
├── learning_plan/
│   └── README.md
├── week_01/
│   ├── README.md
│   ├── sensor_noise.py
│   ├── test_sensor_noise.py
│   └── artifacts/
├── week_02/
│   ├── README.md
│   ├── filtering_and_fusion.py
│   ├── test_filtering_and_fusion.py
│   └── artifacts/
└── ...
```

Keep each week's notes, implementations, tests, and generated outputs together.
Create each weekly directory only when that week begins.

Use a consistent measurement representation containing:

- [ ] Timestamp
- [ ] Sensor type
- [ ] Measured value
- [ ] Measurement covariance

Every experiment should:

- [ ] Use a fixed random seed.
- [ ] Preserve ground truth for evaluation.
- [ ] Plot measurements and estimates.
- [ ] Plot estimation error.
- [ ] Plot or report estimator uncertainty.
- [ ] Include at least one deliberate failure case.

## Tools

- Python
- NumPy
- Matplotlib
- pytest
- Jupyter, optionally

Filtering libraries should only be introduced after implementing the
corresponding method from scratch.

## Evaluation Criteria

### Weekly Implementations: 40%

- [ ] Code runs from a clean environment.
- [ ] Mathematical operations are implemented correctly.
- [ ] Plots clearly show measurements, estimates, and errors.
- [ ] Important behavior is covered by tests.

### Experiments and Failure Analysis: 25%

- [ ] Predictions are recorded before experiments.
- [ ] Parameters are varied systematically.
- [ ] Failure cases are intentionally reproduced.
- [ ] Conclusions explain causes rather than only outcomes.

### Milestone Projects: 15%

- [ ] Components are combined into a complete workflow.
- [ ] Results are compared against ground truth and a baseline.
- [ ] Design and tuning choices are justified.

### Final Project: 20%

- [ ] The complete asynchronous fusion pipeline works.
- [ ] Accuracy and runtime are measured.
- [ ] Outliers and dropouts are handled.
- [ ] Assumptions, limitations, and use cases are documented.

## Final Self-Assessment

The plan is complete when you can answer these questions without relying on
memorized definitions:

- [ ] Why combine these particular sensors?
- [ ] Which parts of the state are observable?
- [ ] What information does the motion model add?
- [ ] What do `Q`, `R`, and `P` mean physically?
- [ ] How do sensor rates and timestamps affect the estimate?
- [ ] How can residuals reveal a problem?
- [ ] Why did the estimator diverge?
- [ ] When is a complementary filter sufficient?
- [ ] When is a standard Kalman filter sufficient?
- [ ] When is an EKF appropriate?
- [ ] When should a different estimator, such as a UKF or particle filter, be
      considered?

## Assumptions

- [ ] Start with basic algebra and introduce mathematics when needed.
- [ ] Use Python and simulation before hardware or ROS 2.
- [ ] Target practical understanding rather than research-level derivations.
- [ ] Implement core algorithms before relying on filtering libraries.
- [ ] Maintain approximately 10 hours of deliberate work per week.
- [ ] Complete the curriculum in 12 weeks, adjusting individual weeks when a
      concept requires more practice.

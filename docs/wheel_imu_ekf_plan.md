# Wheel odometry and ZED 2i IMU EKF plan

## Feasibility and sensor contract

The ZED 2i IMU is already exposed by the real launch file as
`/zed2i/zed_node/imu/data` (`sensor_msgs/Imu`). There is currently no measured
wheel odometry, encoder driver, or vehicle trajectory ground truth in this
repository. `/drive` is a commanded speed and steering angle, not a sensor.
Treat wheel odometry as an **uncalibrated, unavailable physical sensor** until
the encoder hardware, driver, wheel radius, gear ratio, direction, and timing
are verified. Never substitute `/drive` for measured wheel velocity.

The new C++ estimator will accept measured longitudinal wheel speed with a
timestamp and covariance through a configurable `nav_msgs/Odometry` topic.
Its first implementation will estimate planar `x`, `y`, yaw, and forward speed:
the ZED gyro supplies yaw-rate propagation, and measured wheel speed updates
the forward-speed state. Propagate the covariance with the motion-model
Jacobian, use the wheel-speed observation covariance in the update, and publish
`nav_msgs/Odometry` on a separate `/localization/ekf/odom` topic. Do not replace
the reactive planner's existing `base_link` frames or publish a competing TF
until frame and timestamp behavior has been verified. IMU axes, time stamps,
gravity/orientation convention, and `base_link` extrinsics must be checked on
the car before real-world tuning.

Development can use **simulated measured wheel motion** and a simulated IMU,
with Isaac's vehicle pose published independently as reference. A simulated
sensor must derive from wheel/vehicle state, not the requested `/drive` speed.
The real encoder driver and physical calibration remain pending hardware work.

With only gyro yaw rate and measured forward speed, the estimator has no
absolute heading or position correction. Its pose will drift, particularly if
the gyro has a bias or the wheels slip. Report this limitation alongside the
comparison, and use an independent heading or position observation if absolute
drift needs to be bounded later.

## December 8–14, 2026 (Pacific time)

Each day targets 4–5 distinct, reviewable commits, pushed after checks. Do not
create filler commits if a day's work cannot be meaningfully divided or a
required sensor is unavailable. Keep the estimator in C++; Python should be
limited to ROS launch/Isaac scene integration and optional analysis tooling.

| Day | Work and intended commit boundaries | Evidence |
| --- | --- | --- |
| Dec 8 | Document topic and frame contracts; add wheel input configuration and uncalibrated status; define C++ EKF state/API; establish baseline/replay topic list; add build integration. | Config and build checks; actual topic availability recorded. |
| Dec 9 | Implement timestamped IMU propagation; implement covariance/Jacobian; reject invalid/out-of-order data; add deterministic unit tests; push integration. | Stationary and turning trajectories; covariance remains finite. |
| Dec 10 | Implement measured wheel-speed update; propagate speed uncertainty; handle missing/stale wheel data; add wheel measurement tests; expose ROS parameters. | Prediction-only behavior with no wheel input; updates with synthetic data. |
| Dec 11 | Add C++ ROS subscriptions and odometry publisher; add diagnostics; integrate real launch behind a disabled-by-default flag; add simulated sensor hooks; verify no TF or topic conflict. | Launch and package checks; node runs in IMU-only mode when wheel data is absent. |
| Dec 12 | Publish Isaac simulated IMU and measured wheel signal plus independent reference pose; record replay commands; validate timestamp and frame alignment; add integration checks. | Reproducible bag or simulation run with all required topics. |
| Dec 13 | Implement timestamp/frame-aligned trajectory evaluation; compare EKF, wheel-only baseline, and ORB-SLAM3 when usable; calculate translational RMSE and final drift; document failures/dropouts. | Same runs and reference trajectory for every reported result. |
| Dec 14 | Tune measurement/process covariances on a separate development run; validate on a held-out run; document results and real-hardware calibration checklist; resolve integration issues; push final changes. | Reproducible metrics and limitations, without a claimed real-car error when encoder or reference data is unavailable. |

## Comparison limits

The existing `cone_localizer_node` estimates cone positions in `base_link`, not
vehicle position, so its output cannot be used as a position-error baseline.
ORB-SLAM3 is an optional sidecar and its real calibration is marked incomplete.
Use its pose output only after verifying its topic, frame, and initialization.
Absolute position error requires an independent reference trajectory. Without
one, report relative drift/closure and trajectory plots rather than calling
them ground-truth position error.

# Wheel and IMU estimator contract

This estimator is experimental and does not feed `/path`, `/drive_candidate`, or `/drive`.
It publishes no TF. Physical wheel odometry is unavailable until an encoder is
installed and wheel radius, gear ratio, sign, and timestamps are calibrated.

| Signal | Type | Frame and timestamp | Status |
| --- | --- | --- | --- |
| `/zed2i/zed_node/imu/data` | `sensor_msgs/Imu` | IMU frame; sensor stamp | Configured real input; verify on car |
| `/localization/wheel/odom` | `nav_msgs/Odometry` | `base_link` child; sensor stamp | Configurable measured input; absent by default |
| `/localization/ekf/odom` | `nav_msgs/Odometry` | `odom` parent, `base_link` child; IMU stamp | Planned separate output |
| `/sim/imu` | `sensor_msgs/Imu` | Simulated IMU frame; simulation stamp | Planned simulated input |
| `/sim/wheel/odom` | `nav_msgs/Odometry` | Simulated `base_link`; simulation stamp | Planned wheel-state-derived input |
| `/sim/ground_truth/odom` | `nav_msgs/Odometry` | Simulation world; simulation stamp | Planned independent reference |

The wheel observation is `twist.twist.linear.x` in m/s with variance from
`twist.covariance[0]` in (m/s)^2. The producer must set a valid, nonzero stamp
and distinguish its measured child frame from the reference pose. Do not infer
wheel speed from `/drive`, which carries requested motion. A missing wheel
topic means prediction-only operation, not zero speed.

The initial C++ state is `[x, y, yaw, forward_speed]` in metres, radians,
and m/s. Yaw rate comes from IMU `angular_velocity.z` after transforming the
sensor axes to `base_link`. No accelerometer integration or absolute pose update
is assumed. The initial pose is arbitrary; gyro bias and wheel slip cause drift.
Only compare position error with `/sim/ground_truth/odom` or another independent
reference that has verified time and frame alignment. Otherwise report drift,
with its lack of absolute accuracy stated. Check IMU axes, extrinsics, gravity,
clock, and covariance on the vehicle before enabling a real estimator.

Baseline topic audit on 2026-12-08: the repository config names the real ZED
IMU and `/sim/imu`, but no wheel encoder or vehicle ground-truth publisher is
present in the repository. A live ROS graph was not available in this environment;
these are source contracts, not observed topic rates. Replay should capture
`/clock`, IMU, measured wheel odometry when available, EKF odometry, and an
independent reference. Record `/drive` only to correlate commands, never as a
measurement or reference.

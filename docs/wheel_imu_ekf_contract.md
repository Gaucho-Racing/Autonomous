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

`cone_nav/config/wheel_imu_ekf.yaml` keeps `wheel_measurement_enabled: false`
until the physical encoder is installed and calibrated. The declared
`wheel_odom_topic`, `wheel_max_age_sec`, `speed_process_variance`, and
`wheel_speed_variance_fallback` are read by the C++ ROS adapter when it is
explicitly launched. The adapter reads `twist.covariance[0]` when it is
positive and finite, otherwise uses the configured fallback. The core rejects missing,
nonpositive, or nonfinite observation variance rather than assuming certainty.
It rejects a wheel stamp later than the latest IMU or older than the freshness
limit. A bounded late wheel sample uses extra speed random-walk variance for
its age; this is an approximation until delayed-state replay is available.

The real launch starts the estimator only with
`enable_wheel_imu_ekf:=true`. Its wheel subscription stays disabled by default,
so it predicts from the ZED IMU without treating a missing encoder as zero
speed. The Isaac launch also requires `enable_wheel_imu_ekf:=true`; its
`ekf_wheel_measurement_enabled` flag remains false until `/sim/wheel/odom`
publishes wheel-state-derived measurements. Both launch paths publish a
separate `/localization/ekf/odom` and `/localization/ekf/diagnostics`, with no
TF and no drive command. `/sim/imu` and `/sim/wheel/odom` are not yet published
by the current Isaac scene, so enabling the simulated node alone is not an
end-to-end simulation test.
Without measured wheel input the initial forward speed is unknown. The ROS
adapter starts at zero speed with a broad speed covariance and reports a
warning; the resulting stationary position is only a prediction, not evidence
that the vehicle is stationary.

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

# Wheel and IMU EKF validation status — December 14, 2026

## Recorded evidence and limits

No Isaac development bag, held-out bag, or physical encoder data is available in
this checkout. ROS 2 and Isaac are unavailable on the current host. The process
and measurement variances in `cone_nav/config/wheel_imu_ekf.yaml` are starting
values, **not tuned values**. No live position RMSE, final position error,
sensor rate, or real-car result has been measured. The physical wheel input
remains disabled by default. The estimator publishes only a separate odometry
topic and diagnostics; it does not publish TF or control `/drive`.

The C++ unit tests exercise prediction, wheel updates, covariance behavior,
trajectory scoring, and buffering when a wheel message arrives ahead of its
same-stamp IMU. They cannot establish sensor calibration or field accuracy.

## Development and held-out qualification

1. On the Isaac RTX host, verify wheel joint direction, effective radius,
   `base_link` axes, frame IDs, positive variances, and synchronized `/clock`
   stamps. Record a development bag with simulated measured rear wheel motion,
   simulated IMU, independent root-pose reference, and EKF diagnostics using
   `docs/wheel_imu_ekf_replay.md`. Record a separate held-out route and seed.
2. Check the development bag for missing sensor streams, stale wheel samples,
   queue evictions, nonmonotonic stamps, and invalid covariance. Correct sensor
   contracts before tuning. Keep the reference pose out of the estimator.
3. Change `speed_process_variance`, `gyro_yaw_variance`, and wheel variance
   using only the development run. Record each candidate configuration and
   C++ evaluator output. Select one configuration using translational RMSE on
   the development reference, while checking final error and diagnostics.
4. Freeze that configuration, replay the held-out bag, and run the same C++
   evaluator with the independent reference. Report the common scoring window,
   sample/drop counts, translational RMSE, final displacement error, and the
   wheel-only straight-run baseline. Compare ORB-SLAM3 only if its calibrated
   pose topic, frame, and initialization have been verified. Keep the rejected
   candidates and held-out results out of further tuning.
5. Report route, seed, bag path or identifier, command, parameter file, and
   any timing or wheel-sign corrections with the results. The EKF has no
   absolute heading or position update, so drift can grow after alignment.

Without an independent reference, report only relative drift or loop closure
and state its limitation; do not label it position error.

## Physical hardware checklist

- Install an encoder and driver, then verify raw counts, counts per revolution,
  gear ratio, wheel radius under load, left/right direction, and timestamp
  source. Check speed against a separately measured distance and time.
- Measure dropout, quantization, slip, and speed variance across the intended
  operating range. Expose measured wheel speed with stamp, `base_link` child
  frame, and covariance; keep the subscription disabled until verified.
- Check ZED 2i IMU mounting rotation into `base_link`, yaw-rate sign, sampling
  time, gyro bias at rest, time synchronization, and covariance. The current
  node consumes yaw rate only; a nontrivial IMU mounting rotation requires an
  upstream transform or node change before real use.
- Confirm `odom` origin and frame ownership and ensure there is no competing
  TF publisher. Keep the existing drive path unchanged while the EKF remains
  experimental. Use an independent reference trajectory for any real-car
  position-error claim.

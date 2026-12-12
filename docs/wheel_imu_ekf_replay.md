# Isaac wheel and IMU EKF replay

The Isaac scene publishes three distinct simulation-time streams:

| Topic | Source | Frame |
| --- | --- | --- |
| `/sim/imu` | Articulation root angular velocity plus seeded gyro noise/bias | `base_link` |
| `/sim/wheel/odom` | Actual rear wheel joint angular rates times 0.052 m radius, plus seeded noise | `sim_wheel` → `base_link` |
| `/sim/ground_truth/odom` | Articulation root world pose and velocity | `sim_world` → `base_link` |

The wheel stream never reads `/drive` or the reference pose. The reference
stream never reads the EKF or wheel message. IMU orientation and acceleration
are marked unavailable; the estimator uses only yaw rate. Wheel signs default
to `+1` for each rear joint and must be checked against root motion on the
target Isaac asset. Adjust `--rear-left-wheel-sign` and
`--rear-right-wheel-sign` to `-1` if an axis is reversed. A missing or invalid
joint causes the wheel stream to be unavailable, not synthesized from a drive
command. All three messages share one simulation timestamp per scene update.

On the Isaac RTX host, launch the scene and autonomy stack in separate shells:

```bash
ENABLE_LIVESTREAM=0 ./isaac_sim/run_brev.sh --obstacle-scenario clear
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch cone_nav isaac.launch.py enable_rviz:=false \
  enable_wheel_imu_ekf:=true ekf_wheel_measurement_enabled:=true
```

Before driving, check the simulated sensors, their common timestamp, frames,
and positive variances. Include `--with-ekf` only when the EKF node is running:

```bash
./isaac_sim/check_topics.sh --ekf-sensors --with-ekf
ros2 topic hz /sim/imu
ros2 topic hz /sim/wheel/odom
ros2 topic hz /sim/ground_truth/odom
ros2 topic info -v /localization/ekf/odom
ros2 topic info -v /drive
```

Record a replayable input/reference bag and the online EKF output:

```bash
ros2 bag record -o wheel_imu_ekf_run \
  /clock /sim/imu /sim/wheel/odom /sim/ground_truth/odom \
  /localization/ekf/odom /localization/ekf/diagnostics
```

For an isolated replay, start only the estimator with simulation time and
measured simulated wheel input. Play only recorded inputs and reference so a
recorded EKF output does not compete with the replayed estimate:

```bash
ros2 run cone_nav wheel_imu_ekf_node --ros-args \
  --params-file install/cone_nav/share/cone_nav/config/wheel_imu_ekf.yaml \
  -p use_sim_time:=true -p imu_topic:=/sim/imu \
  -p wheel_odom_topic:=/sim/wheel/odom \
  -p wheel_measurement_enabled:=true
ros2 bag play wheel_imu_ekf_run --topics \
  /clock /sim/imu /sim/wheel/odom /sim/ground_truth/odom
```

The current checkout cannot run Isaac or ROS, so no live topic rates, bag, or
position-error numbers are claimed here. A position comparison requires
time-aligned `/sim/ground_truth/odom` and alignment of the arbitrary EKF `odom`
origin to the `sim_world` reference. The estimator has no absolute correction,
so its yaw and position drift even with valid wheel input.

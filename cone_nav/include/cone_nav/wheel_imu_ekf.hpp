#pragma once

#include <array>
#include <cstddef>

namespace cone_nav {

// ROS-independent state contract. The ROS adapter will convert stamped sensor
// messages into these inputs; implementing propagation/update is scheduled next.
struct WheelImuEkfState {
  double x_m = 0.0;
  double y_m = 0.0;
  double yaw_rad = 0.0;
  double forward_speed_mps = 0.0;
};

struct WheelImuEkfCovariance {
  static constexpr std::size_t kDimension = 4;
  std::array<double, kDimension * kDimension> row_major{};
};

struct ImuYawRateSample {
  double stamp_sec = 0.0;
  double yaw_rate_radps = 0.0;
  double yaw_rate_variance = 0.0;
};

struct WheelSpeedSample {
  double stamp_sec = 0.0;
  double forward_speed_mps = 0.0;
  double speed_variance = 0.0;
};

class WheelImuEkf {
 public:
  const WheelImuEkfState& state() const noexcept { return state_; }
  const WheelImuEkfCovariance& covariance() const noexcept { return covariance_; }
  // Spectral density of forward-speed random walk, in (m/s)^2/s.
  bool SetSpeedProcessVariance(double variance_per_sec) noexcept;
  // Maximum permitted delay between a measured wheel stamp and latest IMU.
  bool SetWheelMaxAge(double max_age_sec) noexcept;

  // The first valid IMU stamp sets the time origin without moving the pose.
  // Later samples integrate at their own timestamp. Rejections leave state and
  // covariance unchanged. No wheel samples means IMU-only prediction.
  bool Propagate(const ImuYawRateSample& sample);
  // The wheel observation is measured longitudinal speed (not /drive).
  // Rejects samples before the IMU clock is seeded, in the future, too old,
  // duplicated, or with invalid speed/variance. A bounded delay increases the
  // effective measurement variance by the speed random-walk uncertainty.
  bool UpdateWheelSpeed(const WheelSpeedSample& sample);
  void Reset(const WheelImuEkfState& state,
             const WheelImuEkfCovariance& covariance) noexcept;

 private:
  WheelImuEkfState state_{};
  WheelImuEkfCovariance covariance_{};
  double speed_process_variance_per_sec_ = 0.25;
  double wheel_max_age_sec_ = 0.25;
  double last_imu_stamp_sec_ = 0.0;
  double last_wheel_stamp_sec_ = 0.0;
};

}  // namespace cone_nav

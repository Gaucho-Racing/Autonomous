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

  // These operations will reject invalid and out-of-order sensor samples.
  bool Propagate(const ImuYawRateSample& sample);
  bool UpdateWheelSpeed(const WheelSpeedSample& sample);
  void Reset(const WheelImuEkfState& state,
             const WheelImuEkfCovariance& covariance) noexcept;

 private:
  WheelImuEkfState state_{};
  WheelImuEkfCovariance covariance_{};
  double last_imu_stamp_sec_ = 0.0;
  double last_wheel_stamp_sec_ = 0.0;
};

}  // namespace cone_nav

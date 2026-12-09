#include "cone_nav/wheel_imu_ekf.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

namespace {

using cone_nav::ImuYawRateSample;
using cone_nav::WheelImuEkf;
using cone_nav::WheelImuEkfCovariance;
using cone_nav::WheelImuEkfState;

void Check(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(1);
  }
}

bool Near(double actual, double expected, double tolerance = 1e-9) {
  return std::abs(actual - expected) <= tolerance;
}

void TestStationaryAndNoise() {
  WheelImuEkf ekf;
  Check(ekf.SetSpeedProcessVariance(0.3), "configure speed noise");
  Check(ekf.Propagate({1.0, 0.0, 0.04}), "seed IMU clock");
  Check(ekf.Propagate({2.0, 0.0, 0.04}), "stationary propagation");
  Check(Near(ekf.state().x_m, 0.0) && Near(ekf.state().y_m, 0.0),
        "stationary position");
  const auto& p = ekf.covariance().row_major;
  Check(Near(p[0], 0.1), "integrated speed position variance");
  Check(Near(p[3], 0.15) && Near(p[12], 0.15),
        "position speed cross covariance");
  Check(Near(p[10], 0.04), "gyro yaw variance");
  Check(Near(p[15], 0.3), "speed random walk variance");
}

void TestTurnAndCovariance() {
  WheelImuEkf ekf;
  WheelImuEkfState start;
  start.forward_speed_mps = 1.0;
  ekf.Reset(start, {});
  Check(ekf.Propagate({1.0, 0.0, 0.001}), "seed turning clock");
  const double pi = std::acos(-1.0);
  for (int i = 1; i <= 100; ++i) {
    Check(ekf.Propagate({1.0 + i * 0.01, pi / 2.0, 0.001}),
          "turning propagation");
    const auto& p = ekf.covariance().row_major;
    for (std::size_t row = 0; row < 4; ++row) {
      Check(std::isfinite(p[row * 4 + row]) && p[row * 4 + row] >= 0.0,
            "finite nonnegative variance");
      for (std::size_t col = 0; col < 4; ++col) {
        Check(std::isfinite(p[row * 4 + col]), "finite covariance");
        Check(Near(p[row * 4 + col], p[col * 4 + row], 1e-10),
              "symmetric covariance");
      }
    }
  }
  Check(Near(ekf.state().x_m, 2.0 / pi, 2e-5), "turn x trajectory");
  Check(Near(ekf.state().y_m, 2.0 / pi, 2e-5), "turn y trajectory");
  Check(Near(ekf.state().yaw_rad, pi / 2.0, 1e-10), "turn yaw");
}

void TestRejectedSamplesAreTransactional() {
  WheelImuEkf ekf;
  Check(ekf.Propagate({1.0, 0.0, 0.01}), "seed validation clock");
  Check(ekf.Propagate({2.0, 0.2, 0.01}), "valid sample");
  const auto state = ekf.state();
  const auto covariance = ekf.covariance().row_major;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  Check(!ekf.Propagate({2.0, 0.0, 0.01}), "reject duplicate stamp");
  Check(!ekf.Propagate({1.5, 0.0, 0.01}), "reject old stamp");
  Check(!ekf.Propagate({3.0, nan, 0.01}), "reject NaN gyro");
  Check(!ekf.Propagate({3.0, 0.0, -0.01}), "reject negative variance");
  Check(!ekf.SetSpeedProcessVariance(nan), "reject NaN process noise");
  Check(!ekf.UpdateWheelSpeed({3.0, 1.0, 0.01}),
        "wheel update remains unavailable");
  Check(Near(ekf.state().yaw_rad, state.yaw_rad) &&
            Near(ekf.state().x_m, state.x_m),
        "rejections preserve state");
  Check(ekf.covariance().row_major == covariance,
        "rejections preserve covariance");
  Check(ekf.Propagate({3.0, 0.0, 0.01}),
        "valid sample accepted after rejection");
}

}  // namespace

int main() {
  TestStationaryAndNoise();
  TestTurnAndCovariance();
  TestRejectedSamplesAreTransactional();
  std::cout << "wheel_imu_ekf: 3 tests passed\n";
}

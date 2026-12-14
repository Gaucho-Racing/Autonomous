#include "cone_nav/wheel_measurement_buffer.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

void Check(bool condition, const char* reason) {
  if (!condition) {
    std::cerr << "FAIL: " << reason << '\n';
    std::exit(1);
  }
}

void TestOutOfOrderArrival() {
  cone_nav::WheelMeasurementBuffer buffer(3);
  Check(buffer.Insert({3, 3, 0.01}), "insert future wheel sample");
  Check(buffer.Insert({2, 2, 0.01}), "insert earlier wheel sample");
  Check(!buffer.Insert({2, 2, 0.01}), "reject duplicate stamp");
  Check(buffer.TakeThrough(1).empty(), "wait for IMU clock");
  auto ready = buffer.TakeThrough(2);
  Check(ready.size() == 1 && ready[0].stamp_sec == 2,
        "apply first matching wheel sample");
  ready = buffer.TakeThrough(3);
  Check(ready.size() == 1 && ready[0].stamp_sec == 3,
        "apply later matching wheel sample");
}

void TestBoundAndInvalidData() {
  cone_nav::WheelMeasurementBuffer buffer(2);
  Check(!buffer.Insert({0, 1, 0.01}), "reject zero stamp");
  Check(!buffer.Insert({1, 1, 0}), "reject missing variance");
  Check(!buffer.Insert({1, std::nan(""), 0.01}), "reject NaN speed");
  Check(buffer.Insert({1, 1, 0.01}), "insert first sample");
  Check(buffer.Insert({2, 2, 0.01}), "insert second sample");
  Check(buffer.Insert({3, 3, 0.01}), "prefer newest sample on overflow");
  Check(buffer.evicted_samples() == 1 && buffer.size() == 2,
        "bounded queue records eviction");
  auto ready = buffer.TakeThrough(3);
  Check(ready.size() == 2 && ready[0].stamp_sec == 2 &&
            ready[1].stamp_sec == 3,
        "oldest sample evicted");
}

void TestWheelBeforeMatchingImu() {
  cone_nav::WheelMeasurementBuffer buffer;
  cone_nav::WheelImuEkf ekf;
  Check(buffer.Insert({1.1, 2.0, 0.01}), "queue wheel before IMU");
  Check(ekf.Propagate({1.0, 0.0, 0.0004}), "initialize IMU");
  Check(buffer.TakeThrough(1.0).empty(), "wait for matching IMU");
  Check(ekf.Propagate({1.1, 0.0, 0.0004}), "propagate matching IMU");
  const auto ready = buffer.TakeThrough(1.1);
  Check(ready.size() == 1 && ekf.UpdateWheelSpeed(ready[0]),
        "apply queued measured wheel speed");
  Check(ekf.state().forward_speed_mps > 0.0,
        "queued wheel sample changes speed state");
}

}  // namespace

int main() {
  TestOutOfOrderArrival();
  TestBoundAndInvalidData();
  TestWheelBeforeMatchingImu();
  std::cout << "wheel_measurement_buffer: 3 tests passed\n";
}

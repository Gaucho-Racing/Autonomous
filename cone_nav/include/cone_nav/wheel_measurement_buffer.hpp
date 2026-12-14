#pragma once

#include "cone_nav/wheel_imu_ekf.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <stdexcept>
#include <vector>

namespace cone_nav {

// Holds measured wheel messages that arrive ahead of matching IMU propagation.
// Samples are ordered by sensor stamp; overflowing the bound drops the oldest.
class WheelMeasurementBuffer {
 public:
  explicit WheelMeasurementBuffer(std::size_t capacity = 64)
      : capacity_(capacity) {
    if (capacity == 0) throw std::invalid_argument("wheel buffer capacity is zero");
  }

  bool Insert(const WheelSpeedSample& sample) {
    if (!std::isfinite(sample.stamp_sec) || sample.stamp_sec <= 0.0 ||
        !std::isfinite(sample.forward_speed_mps) ||
        !std::isfinite(sample.speed_variance) ||
        sample.speed_variance <= 0.0) {
      return false;
    }
    auto position = std::lower_bound(
        samples_.begin(), samples_.end(), sample.stamp_sec,
        [](const WheelSpeedSample& queued, double stamp) {
          return queued.stamp_sec < stamp;
        });
    if (position != samples_.end() &&
        position->stamp_sec == sample.stamp_sec) return false;
    if (samples_.size() == capacity_) {
      if (sample.stamp_sec < samples_.front().stamp_sec) return false;
      samples_.pop_front();
      ++evicted_samples_;
      position = std::lower_bound(
          samples_.begin(), samples_.end(), sample.stamp_sec,
          [](const WheelSpeedSample& queued, double stamp) {
            return queued.stamp_sec < stamp;
          });
    }
    samples_.insert(position, sample);
    return true;
  }

  std::vector<WheelSpeedSample> TakeThrough(double imu_stamp_sec) {
    std::vector<WheelSpeedSample> ready;
    if (!std::isfinite(imu_stamp_sec) || imu_stamp_sec <= 0.0) return ready;
    while (!samples_.empty() && samples_.front().stamp_sec <= imu_stamp_sec) {
      ready.push_back(samples_.front());
      samples_.pop_front();
    }
    return ready;
  }

  std::size_t size() const noexcept { return samples_.size(); }
  std::size_t evicted_samples() const noexcept { return evicted_samples_; }

 private:
  std::size_t capacity_;
  std::size_t evicted_samples_ = 0;
  std::deque<WheelSpeedSample> samples_;
};

}  // namespace cone_nav

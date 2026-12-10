#include "cone_nav/wheel_imu_ekf.hpp"

#include <array>
#include <cmath>

namespace cone_nav {
namespace {

constexpr std::size_t kN = WheelImuEkfCovariance::kDimension;
using Matrix = std::array<double, kN * kN>;

double& At(Matrix& matrix, std::size_t row, std::size_t col) {
  return matrix[row * kN + col];
}

double At(const Matrix& matrix, std::size_t row, std::size_t col) {
  return matrix[row * kN + col];
}

bool FiniteState(const WheelImuEkfState& state) {
  return std::isfinite(state.x_m) && std::isfinite(state.y_m) &&
         std::isfinite(state.yaw_rad) &&
         std::isfinite(state.forward_speed_mps);
}

bool FiniteCovariance(const Matrix& covariance) {
  for (double value : covariance) {
    if (!std::isfinite(value)) return false;
  }
  return true;
}

}  // namespace

bool WheelImuEkf::SetSpeedProcessVariance(double variance_per_sec) noexcept {
  if (!std::isfinite(variance_per_sec) || variance_per_sec < 0.0) return false;
  speed_process_variance_per_sec_ = variance_per_sec;
  return true;
}

bool WheelImuEkf::SetWheelMaxAge(double max_age_sec) noexcept {
  if (!std::isfinite(max_age_sec) || max_age_sec < 0.0) return false;
  wheel_max_age_sec_ = max_age_sec;
  return true;
}

void WheelImuEkf::Reset(const WheelImuEkfState& state,
                        const WheelImuEkfCovariance& covariance) noexcept {
  state_ = state;
  covariance_ = covariance;
  last_imu_stamp_sec_ = 0.0;
  last_wheel_stamp_sec_ = 0.0;
}

bool WheelImuEkf::Propagate(const ImuYawRateSample& sample) {
  if (!std::isfinite(sample.stamp_sec) || sample.stamp_sec <= 0.0 ||
      !std::isfinite(sample.yaw_rate_radps) ||
      !std::isfinite(sample.yaw_rate_variance) ||
      sample.yaw_rate_variance < 0.0 || !FiniteState(state_) ||
      !FiniteCovariance(covariance_.row_major)) {
    return false;
  }
  if (last_imu_stamp_sec_ == 0.0) {
    last_imu_stamp_sec_ = sample.stamp_sec;
    return true;
  }
  const double dt = sample.stamp_sec - last_imu_stamp_sec_;
  if (!std::isfinite(dt) || dt <= 0.0) return false;

  const double heading = state_.yaw_rad + 0.5 * sample.yaw_rate_radps * dt;
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  const double distance = state_.forward_speed_mps * dt;
  WheelImuEkfState next = state_;
  next.x_m += distance * c;
  next.y_m += distance * s;
  const double new_yaw = state_.yaw_rad + sample.yaw_rate_radps * dt;
  next.yaw_rad = std::atan2(std::sin(new_yaw), std::cos(new_yaw));
  if (!FiniteState(next)) return false;

  // F = df/d[x, y, yaw, speed] for midpoint-heading integration.
  Matrix f{};
  for (std::size_t i = 0; i < kN; ++i) At(f, i, i) = 1.0;
  At(f, 0, 2) = -distance * s;
  At(f, 1, 2) = distance * c;
  At(f, 0, 3) = dt * c;
  At(f, 1, 3) = dt * s;

  // FP F^T, evaluated without changing the previous covariance.
  Matrix fp{};
  Matrix predicted{};
  for (std::size_t i = 0; i < kN; ++i) {
    for (std::size_t j = 0; j < kN; ++j) {
      for (std::size_t k = 0; k < kN; ++k) {
        At(fp, i, j) += At(f, i, k) * At(covariance_.row_major, k, j);
      }
    }
  }
  for (std::size_t i = 0; i < kN; ++i) {
    for (std::size_t j = 0; j < kN; ++j) {
      for (std::size_t k = 0; k < kN; ++k) {
        At(predicted, i, j) += At(fp, i, k) * At(f, j, k);
      }
    }
  }

  // Gyro measurement variance enters through the midpoint-heading Jacobian.
  const std::array<double, kN> gyro_gain{
      -0.5 * state_.forward_speed_mps * dt * dt * s,
      0.5 * state_.forward_speed_mps * dt * dt * c,
      dt,
      0.0};
  for (std::size_t i = 0; i < kN; ++i) {
    for (std::size_t j = 0; j < kN; ++j) {
      At(predicted, i, j) +=
          gyro_gain[i] * sample.yaw_rate_variance * gyro_gain[j];
    }
  }

  // Continuous speed random walk integrated over the interval. These terms
  // include displacement variance and its correlation with final speed.
  const double q = speed_process_variance_per_sec_;
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  At(predicted, 0, 0) += q * dt3 * c * c / 3.0;
  At(predicted, 0, 1) += q * dt3 * c * s / 3.0;
  At(predicted, 1, 0) += q * dt3 * c * s / 3.0;
  At(predicted, 1, 1) += q * dt3 * s * s / 3.0;
  At(predicted, 0, 3) += q * dt2 * c / 2.0;
  At(predicted, 3, 0) += q * dt2 * c / 2.0;
  At(predicted, 1, 3) += q * dt2 * s / 2.0;
  At(predicted, 3, 1) += q * dt2 * s / 2.0;
  At(predicted, 3, 3) += q * dt;

  if (!FiniteCovariance(predicted)) return false;
  state_ = next;
  covariance_.row_major = predicted;
  last_imu_stamp_sec_ = sample.stamp_sec;
  return true;
}

bool WheelImuEkf::UpdateWheelSpeed(const WheelSpeedSample& sample) {
  if (last_imu_stamp_sec_ == 0.0 || !std::isfinite(sample.stamp_sec) ||
      sample.stamp_sec <= 0.0 || sample.stamp_sec <= last_wheel_stamp_sec_ ||
      !std::isfinite(sample.forward_speed_mps) ||
      !std::isfinite(sample.speed_variance) || sample.speed_variance <= 0.0 ||
      !FiniteState(state_) || !FiniteCovariance(covariance_.row_major)) {
    return false;
  }
  const double age = last_imu_stamp_sec_ - sample.stamp_sec;
  if (!std::isfinite(age) || age < 0.0 || age > wheel_max_age_sec_) {
    return false;
  }

  // H = [0, 0, 0, 1]. For a bounded late sample, speed random-walk noise
  // accumulated over its age is added to R. Exact delayed-state replay is
  // deferred; reject older data rather than silently applying it as current.
  const double observation_variance =
      sample.speed_variance + speed_process_variance_per_sec_ * age;
  const Matrix& p = covariance_.row_major;
  const double innovation_variance = At(p, 3, 3) + observation_variance;
  if (!std::isfinite(observation_variance) ||
      !std::isfinite(innovation_variance) || innovation_variance <= 0.0 ||
      At(p, 3, 3) < 0.0) {
    return false;
  }

  std::array<double, kN> gain{};
  for (std::size_t i = 0; i < kN; ++i) {
    gain[i] = At(p, i, 3) / innovation_variance;
  }
  const double residual = sample.forward_speed_mps - state_.forward_speed_mps;
  WheelImuEkfState next = state_;
  next.x_m += gain[0] * residual;
  next.y_m += gain[1] * residual;
  const double new_yaw = next.yaw_rad + gain[2] * residual;
  next.yaw_rad = std::atan2(std::sin(new_yaw), std::cos(new_yaw));
  next.forward_speed_mps += gain[3] * residual;
  if (!FiniteState(next)) return false;

  // Joseph update, P' = (I-KH) P (I-KH)^T + K R K^T.
  Matrix a{};
  for (std::size_t i = 0; i < kN; ++i) {
    At(a, i, i) = 1.0;
    At(a, i, 3) -= gain[i];
  }
  Matrix ap{};
  Matrix updated{};
  for (std::size_t i = 0; i < kN; ++i) {
    for (std::size_t j = 0; j < kN; ++j) {
      for (std::size_t k = 0; k < kN; ++k) {
        At(ap, i, j) += At(a, i, k) * At(p, k, j);
      }
    }
  }
  for (std::size_t i = 0; i < kN; ++i) {
    for (std::size_t j = 0; j < kN; ++j) {
      for (std::size_t k = 0; k < kN; ++k) {
        At(updated, i, j) += At(ap, i, k) * At(a, j, k);
      }
      At(updated, i, j) += gain[i] * observation_variance * gain[j];
    }
  }
  // Counter tiny roundoff asymmetry before publishing this covariance.
  for (std::size_t i = 0; i < kN; ++i) {
    for (std::size_t j = i + 1; j < kN; ++j) {
      const double average = 0.5 * (At(updated, i, j) + At(updated, j, i));
      At(updated, i, j) = average;
      At(updated, j, i) = average;
    }
  }
  if (!FiniteCovariance(updated)) return false;
  state_ = next;
  covariance_.row_major = updated;
  last_wheel_stamp_sec_ = sample.stamp_sec;
  return true;
}

}  // namespace cone_nav

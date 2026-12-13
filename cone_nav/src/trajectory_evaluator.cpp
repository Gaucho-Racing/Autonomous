#include "cone_nav/trajectory_evaluator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace cone_nav {
namespace {

double Wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

void ValidateTrajectory(const std::vector<TimedPose2D>& samples,
                        const std::string& name) {
  if (samples.empty()) throw std::invalid_argument(name + ": empty trajectory");
  const std::string& frame = samples.front().frame_id;
  if (frame.empty()) throw std::invalid_argument(name + ": missing frame");
  double last_stamp = -std::numeric_limits<double>::infinity();
  for (const auto& sample : samples) {
    if (sample.frame_id != frame || !std::isfinite(sample.stamp_sec) ||
        sample.stamp_sec <= 0.0 || sample.stamp_sec <= last_stamp ||
        !std::isfinite(sample.x_m) || !std::isfinite(sample.y_m) ||
        !std::isfinite(sample.yaw_rad)) {
      throw std::invalid_argument(name + ": frame/time/value contract broken");
    }
    last_stamp = sample.stamp_sec;
  }
}

bool InterpolateAt(const std::vector<TimedPose2D>& samples, double stamp,
                   double max_gap, TimedPose2D* result) {
  const auto upper = std::lower_bound(
      samples.begin(), samples.end(), stamp,
      [](const TimedPose2D& pose, double time) { return pose.stamp_sec < time; });
  if (upper != samples.end() && upper->stamp_sec == stamp) {
    *result = *upper;
    return true;
  }
  if (upper == samples.begin() || upper == samples.end()) return false;
  const auto& before = *(upper - 1);
  const auto& after = *upper;
  const double interval = after.stamp_sec - before.stamp_sec;
  if (interval > max_gap) return false;
  const double fraction = (stamp - before.stamp_sec) / interval;
  result->stamp_sec = stamp;
  result->x_m = before.x_m + fraction * (after.x_m - before.x_m);
  result->y_m = before.y_m + fraction * (after.y_m - before.y_m);
  result->yaw_rad = Wrap(before.yaw_rad +
                         fraction * Wrap(after.yaw_rad - before.yaw_rad));
  result->frame_id = before.frame_id;
  return true;
}

struct Alignment {
  double c = 1.0;
  double s = 0.0;
  double tx = 0.0;
  double ty = 0.0;
};

Alignment InitialAlignment(const TimedPose2D& reference,
                           const TimedPose2D& estimate) {
  const double yaw_delta = Wrap(reference.yaw_rad - estimate.yaw_rad);
  Alignment alignment;
  alignment.c = std::cos(yaw_delta);
  alignment.s = std::sin(yaw_delta);
  alignment.tx = reference.x_m -
                 (alignment.c * estimate.x_m - alignment.s * estimate.y_m);
  alignment.ty = reference.y_m -
                 (alignment.s * estimate.x_m + alignment.c * estimate.y_m);
  return alignment;
}

double DisplacementError(const TimedPose2D& reference,
                         const TimedPose2D& estimate,
                         const Alignment& alignment) {
  const double x = alignment.c * estimate.x_m -
                   alignment.s * estimate.y_m + alignment.tx;
  const double y = alignment.s * estimate.x_m +
                   alignment.c * estimate.y_m + alignment.ty;
  return std::hypot(x - reference.x_m, y - reference.y_m);
}

}  // namespace

std::vector<TimedPose2D> IntegrateWheelOnly(
    const std::vector<TimedWheelSpeed>& measurements) {
  if (measurements.empty()) {
    throw std::invalid_argument("wheel-only: missing measured wheel input");
  }
  std::vector<TimedPose2D> result;
  result.reserve(measurements.size());
  double x = 0.0;
  double last_stamp = 0.0;
  double last_speed = 0.0;
  for (const auto& sample : measurements) {
    if (!std::isfinite(sample.stamp_sec) || sample.stamp_sec <= last_stamp ||
        !std::isfinite(sample.speed_mps) ||
        !std::isfinite(sample.variance_mps2) ||
        sample.variance_mps2 <= 0.0) {
      throw std::invalid_argument("wheel-only: invalid measured speed");
    }
    if (last_stamp > 0.0) {
      x += 0.5 * (last_speed + sample.speed_mps) *
           (sample.stamp_sec - last_stamp);
    }
    if (!std::isfinite(x)) {
      throw std::invalid_argument("wheel-only: integration overflow");
    }
    result.push_back({sample.stamp_sec, x, 0.0, 0.0,
                      "wheel_dead_reckoning"});
    last_stamp = sample.stamp_sec;
    last_speed = sample.speed_mps;
  }
  return result;
}

TrajectoryComparison CompareTrajectories(
    const std::vector<TimedPose2D>& independent_reference,
    const std::vector<NamedTrajectory>& candidates,
    double max_interpolation_gap_sec,
    const std::string& expected_reference_frame) {
  ValidateTrajectory(independent_reference, "independent reference");
  if (independent_reference.front().frame_id != expected_reference_frame ||
      expected_reference_frame.empty()) {
    throw std::invalid_argument("independent reference frame mismatch");
  }
  if (candidates.empty() || !std::isfinite(max_interpolation_gap_sec) ||
      max_interpolation_gap_sec <= 0.0) {
    throw std::invalid_argument("missing candidates or invalid gap limit");
  }
  for (const auto& candidate : candidates) {
    if (candidate.name.empty()) {
      throw std::invalid_argument("candidate name is empty");
    }
    ValidateTrajectory(candidate.poses, candidate.name);
  }

  TrajectoryComparison comparison;
  comparison.reference_samples = independent_reference.size();
  std::vector<std::size_t> common_indices;
  for (std::size_t index = 0; index < independent_reference.size(); ++index) {
    const double stamp = independent_reference[index].stamp_sec;
    bool all_present = true;
    for (const auto& candidate : candidates) {
      TimedPose2D sampled;
      if (!InterpolateAt(candidate.poses, stamp, max_interpolation_gap_sec,
                         &sampled)) {
        all_present = false;
        break;
      }
    }
    if (all_present) common_indices.push_back(index);
  }
  comparison.common_samples = common_indices.size();
  comparison.dropped_reference_samples =
      comparison.reference_samples - comparison.common_samples;
  if (comparison.common_samples < 2) {
    throw std::invalid_argument("fewer than two common reference timestamps");
  }
  comparison.start_stamp_sec =
      independent_reference[common_indices.front()].stamp_sec;
  comparison.end_stamp_sec =
      independent_reference[common_indices.back()].stamp_sec;
  for (const auto& candidate : candidates) {
    TimedPose2D initial_estimate;
    InterpolateAt(candidate.poses, comparison.start_stamp_sec,
                  max_interpolation_gap_sec, &initial_estimate);
    const Alignment alignment = InitialAlignment(
        independent_reference[common_indices.front()], initial_estimate);
    double sum_squared_error = 0.0;
    double final_error = 0.0;
    for (const std::size_t index : common_indices) {
      TimedPose2D estimate;
      InterpolateAt(candidate.poses, independent_reference[index].stamp_sec,
                    max_interpolation_gap_sec, &estimate);
      final_error = DisplacementError(independent_reference[index], estimate,
                                      alignment);
      sum_squared_error += final_error * final_error;
    }
    const double rmse =
        std::sqrt(sum_squared_error / comparison.common_samples);
    if (!std::isfinite(rmse) || !std::isfinite(final_error)) {
      throw std::invalid_argument("trajectory metric overflow");
    }
    comparison.metrics.push_back({candidate.name, rmse, final_error});
  }
  return comparison;
}

}  // namespace cone_nav

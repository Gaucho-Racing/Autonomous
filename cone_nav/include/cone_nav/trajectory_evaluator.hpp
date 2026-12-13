#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace cone_nav {

struct TimedPose2D {
  double stamp_sec = 0.0;
  double x_m = 0.0;
  double y_m = 0.0;
  double yaw_rad = 0.0;
  std::string frame_id;
};

struct TimedWheelSpeed {
  double stamp_sec = 0.0;
  double speed_mps = 0.0;
  double variance_mps2 = 0.0;
};

struct NamedTrajectory {
  std::string name;
  std::vector<TimedPose2D> poses;
};

struct TrajectoryMetrics {
  std::string name;
  double translation_rmse_m = 0.0;
  double final_displacement_error_m = 0.0;
};

struct TrajectoryComparison {
  std::size_t reference_samples = 0;
  std::size_t common_samples = 0;
  std::size_t dropped_reference_samples = 0;
  double start_stamp_sec = 0.0;
  double end_stamp_sec = 0.0;
  std::vector<TrajectoryMetrics> metrics;
};

// Straight-heading integration of measured wheel speed. This baseline has no
// heading sensor and is only a meaningful trajectory baseline on straight runs.
// No drive command, reference pose, or EKF estimate enters this integration.
std::vector<TimedPose2D> IntegrateWheelOnly(
    const std::vector<TimedWheelSpeed>& measurements);

// All candidates are scored at the same independent-reference timestamps.
// Each candidate's first common pose is aligned by one fixed planar SE(2)
// transform; no later reference pose enters the estimate or alignment.
// Throws std::invalid_argument on missing/invalid reference, frame changes,
// invalid samples, or insufficient common coverage.
TrajectoryComparison CompareTrajectories(
    const std::vector<TimedPose2D>& independent_reference,
    const std::vector<NamedTrajectory>& candidates,
    double max_interpolation_gap_sec,
    const std::string& expected_reference_frame = "sim_world");

}  // namespace cone_nav

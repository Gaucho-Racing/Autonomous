#include "cone_nav/trajectory_evaluator.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

using cone_nav::NamedTrajectory;
using cone_nav::TimedPose2D;
using cone_nav::TimedWheelSpeed;

void Check(bool condition, const char* reason) {
  if (!condition) {
    std::cerr << "FAIL: " << reason << '\n';
    std::exit(1);
  }
}

bool Near(double actual, double expected, double tolerance = 1e-9) {
  return std::abs(actual - expected) <= tolerance;
}

void TestAlignedComparisonAndWheelBaseline() {
  const std::vector<TimedPose2D> reference{{1, 0, 0, 0, "sim_world"},
                                            {2, 1, 0, 0, "sim_world"},
                                            {3, 2, 0, 0, "sim_world"}};
  const auto wheel = cone_nav::IntegrateWheelOnly(
      {{1, 1, 0.01}, {2, 1, 0.01}, {3, 1, 0.01}});
  const double pi = std::acos(-1.0);
  const std::vector<TimedPose2D> ekf{{1, 10, 10, pi / 2, "odom"},
                                      {2, 10, 11, pi / 2, "odom"},
                                      {3, 10, 13, pi / 2, "odom"}};
  const auto result = cone_nav::CompareTrajectories(
      reference, {NamedTrajectory{"ekf", ekf},
                  NamedTrajectory{"wheel_only", wheel}}, 1.0);
  Check(result.common_samples == 3 && result.dropped_reference_samples == 0,
        "same three reference stamps for both candidates");
  Check(Near(result.metrics[0].translation_rmse_m, std::sqrt(1.0 / 3.0)),
        "initial SE2 alignment and EKF RMSE");
  Check(Near(result.metrics[0].final_displacement_error_m, 1.0),
        "final displacement error");
  Check(Near(result.metrics[1].translation_rmse_m, 0.0),
        "measured wheel-only straight baseline");
}

void TestInterpolationAndDropouts() {
  const std::vector<TimedPose2D> reference{{1, 0, 0, 0, "sim_world"},
                                            {2, 1, 0, 0, "sim_world"},
                                            {3, 2, 0, 0, "sim_world"}};
  const std::vector<TimedPose2D> sparse{{1, 0, 0, 0, "odom"},
                                         {3, 2, 0, 0, "odom"}};
  const std::vector<TimedPose2D> dense{{1, 0, 0, 0, "wheel"},
                                        {2, 1, 0, 0, "wheel"},
                                        {3, 2, 0, 0, "wheel"}};
  const auto result = cone_nav::CompareTrajectories(
      reference, {{"ekf", sparse}, {"wheel", dense}}, 0.5);
  Check(result.common_samples == 2 && result.dropped_reference_samples == 1,
        "gap excludes the same reference stamp from both scores");
  Check(Near(result.start_stamp_sec, 1) && Near(result.end_stamp_sec, 3),
        "common evaluation window");
  const std::vector<TimedPose2D> shifted{{0.5, -0.5, 0, 0, "odom"},
                                          {1.5, 0.5, 0, 0, "odom"},
                                          {2.5, 1.5, 0, 0, "odom"},
                                          {3.5, 2.5, 0, 0, "odom"}};
  const auto interpolated = cone_nav::CompareTrajectories(
      reference, {{"ekf", shifted}}, 1.0);
  Check(Near(interpolated.metrics[0].translation_rmse_m, 0),
        "timestamp interpolation matches reference");
}

void TestInvalidInputs() {
  const std::vector<TimedPose2D> reference{{1, 0, 0, 0, "sim_world"},
                                            {2, 1, 0, 0, "sim_world"}};
  bool rejected = false;
  try {
    cone_nav::CompareTrajectories(
        {{1, 0, 0, 0, "odom"}, {2, 1, 0, 0, "odom"}},
        {{"ekf", reference}}, 1.0);
  } catch (const std::invalid_argument&) { rejected = true; }
  Check(rejected, "non-reference frame is rejected");
  rejected = false;
  try {
    cone_nav::CompareTrajectories(reference,
        {{"ekf", {{2, 0, 0, 0, "odom"}, {1, 1, 0, 0, "odom"}}}}, 1.0);
  } catch (const std::invalid_argument&) { rejected = true; }
  Check(rejected, "out-of-order candidate rejected");
  rejected = false;
  try { cone_nav::IntegrateWheelOnly({}); }
  catch (const std::invalid_argument&) { rejected = true; }
  Check(rejected, "wheel baseline requires measured input");
}

}  // namespace

int main() {
  TestAlignedComparisonAndWheelBaseline();
  TestInterpolationAndDropouts();
  TestInvalidInputs();
  std::cout << "trajectory_evaluator: 3 tests passed\n";
}

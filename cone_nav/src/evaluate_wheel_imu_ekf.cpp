#include "cone_nav/trajectory_evaluator.hpp"

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

std::vector<std::string> Split(const std::string& line) {
  std::vector<std::string> fields;
  std::istringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) fields.push_back(field);
  return fields;
}

double Number(const std::string& field) {
  std::size_t consumed = 0;
  const double value = std::stod(field, &consumed);
  if (consumed != field.size()) throw std::invalid_argument("invalid CSV number");
  return value;
}

void StripCarriageReturn(std::string* line) {
  if (!line->empty() && line->back() == '\r') line->pop_back();
}

std::vector<cone_nav::TimedPose2D> ReadPoses(const std::string& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open pose CSV: " + path);
  std::string line;
  if (!std::getline(input, line)) {
    throw std::invalid_argument("pose CSV header missing: " + path);
  }
  StripCarriageReturn(&line);
  if (line != "stamp_sec,x_m,y_m,yaw_rad,frame_id") {
    throw std::invalid_argument("pose CSV header mismatch: " + path);
  }
  std::vector<cone_nav::TimedPose2D> poses;
  while (std::getline(input, line)) {
    StripCarriageReturn(&line);
    if (line.empty()) continue;
    const auto fields = Split(line);
    if (fields.size() != 5) throw std::invalid_argument("pose CSV row broken");
    poses.push_back({Number(fields[0]), Number(fields[1]), Number(fields[2]),
                     Number(fields[3]), fields[4]});
  }
  return poses;
}

std::vector<cone_nav::TimedWheelSpeed> ReadWheel(const std::string& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open wheel CSV: " + path);
  std::string line;
  if (!std::getline(input, line)) {
    throw std::invalid_argument("wheel CSV header missing: " + path);
  }
  StripCarriageReturn(&line);
  if (line != "stamp_sec,speed_mps,variance_mps2") {
    throw std::invalid_argument("wheel CSV header mismatch: " + path);
  }
  std::vector<cone_nav::TimedWheelSpeed> samples;
  while (std::getline(input, line)) {
    StripCarriageReturn(&line);
    if (line.empty()) continue;
    const auto fields = Split(line);
    if (fields.size() != 3) throw std::invalid_argument("wheel CSV row broken");
    samples.push_back({Number(fields[0]), Number(fields[1]), Number(fields[2])});
  }
  return samples;
}

}  // namespace

int main(int argc, char** argv) {
  std::string reference_path;
  std::string ekf_path;
  std::string wheel_path;
  std::string orb_path;
  bool orb_verified = false;
  double max_gap = 0.25;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string option = argv[i];
      if (option == "--orb-verified") {
        orb_verified = true;
        continue;
      }
      if (i + 1 == argc) throw std::invalid_argument("missing option value");
      const std::string value = argv[++i];
      if (option == "--reference") reference_path = value;
      else if (option == "--ekf") ekf_path = value;
      else if (option == "--wheel") wheel_path = value;
      else if (option == "--orb") orb_path = value;
      else if (option == "--max-gap") max_gap = Number(value);
      else throw std::invalid_argument("unknown option: " + option);
    }
    if (reference_path.empty() || ekf_path.empty() || wheel_path.empty()) {
      throw std::invalid_argument(
          "usage: evaluate_wheel_imu_ekf --reference REF.csv --ekf EKF.csv "
          "--wheel WHEEL.csv [--orb ORB.csv --orb-verified] "
          "[--max-gap seconds]");
    }
    const auto reference = ReadPoses(reference_path);
    const auto ekf = ReadPoses(ekf_path);
    const auto wheel = cone_nav::IntegrateWheelOnly(ReadWheel(wheel_path));
    const std::vector<cone_nav::NamedTrajectory> primary{
        {"ekf", ekf}, {"wheel_only_straight_heading", wheel}};
    auto result = cone_nav::CompareTrajectories(reference, primary, max_gap);
    if (!orb_path.empty()) {
      if (!orb_verified) {
        std::cerr << "ORB-SLAM3 omitted: verify pose topic, frame, calibration "
                     "and initialization, then pass --orb-verified\n";
      } else {
        try {
          auto candidates = primary;
          candidates.push_back({"orbslam3", ReadPoses(orb_path)});
          result = cone_nav::CompareTrajectories(reference, candidates, max_gap);
        } catch (const std::exception& error) {
          std::cerr << "ORB-SLAM3 unavailable: " << error.what() << '\n';
        }
      }
    }
    std::cout << std::setprecision(12);
    std::cout << "reference_samples=" << result.reference_samples
              << ",common_samples=" << result.common_samples
              << ",dropped_reference_samples=" << result.dropped_reference_samples
              << ",start_stamp_sec=" << result.start_stamp_sec
              << ",end_stamp_sec=" << result.end_stamp_sec << '\n';
    std::cout << "name,translation_rmse_m,final_displacement_error_m\n";
    for (const auto& metric : result.metrics) {
      std::cout << metric.name << ',' << metric.translation_rmse_m << ','
                << metric.final_displacement_error_m << '\n';
    }
  } catch (const std::exception& error) {
    std::cerr << "evaluation failed: " << error.what() << '\n';
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}

#include "cone_nav/wheel_imu_ekf.hpp"
#include "cone_nav/wheel_measurement_buffer.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

double StampSeconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) + 1e-9 * stamp.nanosec;
}

class WheelImuEkfNode final : public rclcpp::Node {
 public:
  WheelImuEkfNode() : Node("wheel_imu_ekf_node") {
    const auto imu_topic = declare_parameter<std::string>(
        "imu_topic", "/zed2i/zed_node/imu/data");
    const auto wheel_topic = declare_parameter<std::string>(
        "wheel_odom_topic", "/localization/wheel/odom");
    const auto output_topic = declare_parameter<std::string>(
        "output_odom_topic", "/localization/ekf/odom");
    const auto diagnostics_topic = declare_parameter<std::string>(
        "diagnostics_topic", "/localization/ekf/diagnostics");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    expected_imu_frame_ = declare_parameter<std::string>("expected_imu_frame", "");
    wheel_enabled_ = declare_parameter<bool>("wheel_measurement_enabled", false);
    const bool publish_tf = declare_parameter<bool>("publish_tf", false);
    const double speed_process_variance =
        declare_parameter<double>("speed_process_variance", 0.25);
    const double wheel_max_age =
        declare_parameter<double>("wheel_max_age_sec", 0.25);
    wheel_max_age_sec_ = wheel_max_age;
    gyro_variance_fallback_ =
        declare_parameter<double>("gyro_yaw_variance", 0.0004);
    wheel_variance_fallback_ =
        declare_parameter<double>("wheel_speed_variance_fallback", 0.04);
    const double initial_yaw_variance =
        declare_parameter<double>("initial_yaw_variance", 3.29);
    const double initial_speed_variance =
        declare_parameter<double>("initial_speed_variance", 25.0);

    if (imu_topic.empty() || wheel_topic.empty() || output_topic.empty() ||
        diagnostics_topic.empty() || odom_frame_.empty() || base_frame_.empty() ||
        imu_topic == wheel_topic || output_topic == imu_topic ||
        output_topic == wheel_topic || publish_tf ||
        !std::isfinite(gyro_variance_fallback_) ||
        gyro_variance_fallback_ <= 0.0 ||
        !std::isfinite(wheel_variance_fallback_) ||
        wheel_variance_fallback_ <= 0.0 ||
        !std::isfinite(initial_yaw_variance) || initial_yaw_variance <= 0.0 ||
        !std::isfinite(initial_speed_variance) ||
        initial_speed_variance <= 0.0 ||
        !ekf_.SetSpeedProcessVariance(speed_process_variance) ||
        !ekf_.SetWheelMaxAge(wheel_max_age)) {
      throw std::invalid_argument("invalid wheel IMU EKF configuration");
    }

    // Yaw is relative to the first IMU sample and speed is unknown without a
    // wheel measurement. Do not claim that initial zero speed is exact.
    cone_nav::WheelImuEkfCovariance initial_covariance;
    initial_covariance.row_major[10] = initial_yaw_variance;
    initial_covariance.row_major[15] = initial_speed_variance;
    ekf_.Reset({}, initial_covariance);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(output_topic, 10);
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        diagnostics_topic, 10);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { OnImu(*msg); });
    if (wheel_enabled_) {
      wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(
          wheel_topic, rclcpp::SensorDataQoS(),
          [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { OnWheel(*msg); });
    }
    diagnostics_timer_ = create_wall_timer(
        std::chrono::seconds(1), [this]() { PublishDiagnostics(); });
    RCLCPP_WARN(get_logger(),
                "EKF is experimental; wheel input %s, no TF or drive output",
                wheel_enabled_ ? "enabled" : "disabled");
  }

 private:
  void OnImu(const sensor_msgs::msg::Imu& msg) {
    if (!expected_imu_frame_.empty() &&
        msg.header.frame_id != expected_imu_frame_) {
      ++rejected_imu_;
      return;
    }
    double variance = msg.angular_velocity_covariance[8];
    if (!std::isfinite(variance) || variance <= 0.0) {
      variance = gyro_variance_fallback_;
    }
    const cone_nav::ImuYawRateSample sample{
        StampSeconds(msg.header.stamp), msg.angular_velocity.z, variance};
    if (!ekf_.Propagate(sample)) {
      ++rejected_imu_;
      return;
    }
    last_imu_stamp_ = msg.header.stamp;
    last_yaw_rate_ = msg.angular_velocity.z;
    last_yaw_rate_variance_ = variance;
    ++accepted_imu_;
    for (const auto& wheel :
         pending_wheel_.TakeThrough(StampSeconds(last_imu_stamp_))) {
      ApplyWheel(wheel, false);
    }
    PublishOdometry();
  }

  void OnWheel(const nav_msgs::msg::Odometry& msg) {
    if (msg.child_frame_id != base_frame_) {
      ++rejected_wheel_;
      return;
    }
    double variance = msg.twist.covariance[0];
    if (!std::isfinite(variance) || variance <= 0.0) {
      variance = wheel_variance_fallback_;
    }
    const cone_nav::WheelSpeedSample sample{
        StampSeconds(msg.header.stamp), msg.twist.twist.linear.x, variance};
    // DDS can deliver a measured wheel sample before its same-stamp IMU.
    // Wait for IMU propagation instead of misclassifying it as invalid.
    if (sample.stamp_sec > StampSeconds(last_imu_stamp_)) {
      if (!pending_wheel_.Insert(sample)) ++rejected_wheel_;
      return;
    }
    ApplyWheel(sample);
  }

  void ApplyWheel(const cone_nav::WheelSpeedSample& sample,
                  bool publish = true) {
    if (!ekf_.UpdateWheelSpeed(sample)) {
      ++rejected_wheel_;
      return;
    }
    ++accepted_wheel_;
    last_wheel_stamp_sec_ = sample.stamp_sec;
    if (publish) PublishOdometry();
  }

  void PublishOdometry() {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = last_imu_stamp_;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    const auto& state = ekf_.state();
    const auto& p = ekf_.covariance().row_major;
    odom.pose.pose.position.x = state.x_m;
    odom.pose.pose.position.y = state.y_m;
    odom.pose.pose.orientation.z = std::sin(state.yaw_rad / 2.0);
    odom.pose.pose.orientation.w = std::cos(state.yaw_rad / 2.0);
    const int pose_axes[3] = {0, 1, 5};
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        odom.pose.covariance[pose_axes[row] * 6 + pose_axes[col]] =
            p[row * 4 + col];
      }
    }
    odom.pose.covariance[14] = 1e6;  // z is unobserved.
    odom.pose.covariance[21] = 1e6;  // roll is unobserved.
    odom.pose.covariance[28] = 1e6;  // pitch is unobserved.
    odom.twist.twist.linear.x = state.forward_speed_mps;
    odom.twist.twist.angular.z = last_yaw_rate_;
    odom.twist.covariance[0] = p[15];
    odom.twist.covariance[7] = 1e6;
    odom.twist.covariance[14] = 1e6;
    odom.twist.covariance[21] = 1e6;
    odom.twist.covariance[28] = 1e6;
    odom.twist.covariance[35] = last_yaw_rate_variance_;
    odom_pub_->publish(odom);
  }

  void PublishDiagnostics() {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now().to_msg();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "wheel_imu_ekf";
    status.hardware_id = "zed2i_and_wheel_encoder";
    const double imu_age = StampSeconds(array.header.stamp) -
                           StampSeconds(last_imu_stamp_);
    const bool imu_stale = accepted_imu_ == 0 || imu_age > 1.0;
    const double wheel_age = StampSeconds(array.header.stamp) -
                             last_wheel_stamp_sec_;
    const bool wheel_stale = !wheel_enabled_ || accepted_wheel_ == 0 ||
                             wheel_age > wheel_max_age_sec_;
    status.level = imu_stale || wheel_stale
                       ? diagnostic_msgs::msg::DiagnosticStatus::WARN
                       : diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = imu_stale
                         ? "IMU unavailable or stale"
                         : (wheel_stale
                                ? "Wheel speed unobserved; IMU-only prediction"
                                : "Relative odometry; absolute pose can drift");
    auto add_value = [&status](const std::string& key, const std::string& value) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = key;
      item.value = value;
      status.values.push_back(item);
    };
    add_value("wheel_enabled", wheel_enabled_ ? "true" : "false");
    add_value("accepted_imu", std::to_string(accepted_imu_));
    add_value("rejected_imu", std::to_string(rejected_imu_));
    add_value("accepted_wheel", std::to_string(accepted_wheel_));
    add_value("rejected_wheel", std::to_string(rejected_wheel_));
    add_value("pending_wheel", std::to_string(pending_wheel_.size()));
    add_value("evicted_wheel", std::to_string(pending_wheel_.evicted_samples()));
    array.status.push_back(status);
    diagnostics_pub_->publish(array);
  }

  cone_nav::WheelImuEkf ekf_;
  cone_nav::WheelMeasurementBuffer pending_wheel_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string expected_imu_frame_;
  bool wheel_enabled_ = false;
  double gyro_variance_fallback_ = 0.0004;
  double wheel_variance_fallback_ = 0.04;
  double wheel_max_age_sec_ = 0.25;
  double last_yaw_rate_ = 0.0;
  double last_yaw_rate_variance_ = 0.0;
  builtin_interfaces::msg::Time last_imu_stamp_{};
  double last_wheel_stamp_sec_ = 0.0;
  std::uint64_t accepted_imu_ = 0;
  std::uint64_t rejected_imu_ = 0;
  std::uint64_t accepted_wheel_ = 0;
  std::uint64_t rejected_wheel_ = 0;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<WheelImuEkfNode>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("wheel_imu_ekf_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

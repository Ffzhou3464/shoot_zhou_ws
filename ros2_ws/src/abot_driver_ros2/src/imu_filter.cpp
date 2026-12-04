#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <regex>
#include <string>
#include <stdexcept>
#include <iterator>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_srvs/srv/empty.hpp"

using namespace std::chrono_literals;

class AbotImuFilter final : public rclcpp::Node
{
public:
  AbotImuFilter() : Node("abot_imu_filter")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/imu/data_raw");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/imu/data");
    frame_id_ = declare_parameter<std::string>("frame_id", "base_imu");
    calibration_duration_s_ = declare_parameter<double>("calibration_duration_s", 60.0);
    cutoff_hz_ = declare_parameter<double>("cutoff_hz", 25.0);
    auto_calibrate_ = declare_parameter<bool>("perform_calibration", true);
    calibration_file_ = declare_parameter<std::string>("calibration_file", default_calibration_path());
    if (calibration_duration_s_ <= 0.0 || cutoff_hz_ < 0.0) {
      throw std::invalid_argument("calibration_duration_s must be positive and cutoff_hz non-negative");
    }
    publisher_ = create_publisher<sensor_msgs::msg::Imu>(output_topic, 50);
    subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      input_topic, 50, std::bind(&AbotImuFilter::raw_callback, this, std::placeholders::_1));
    service_ = create_service<std_srvs::srv::Empty>(
      "/imu/calibrate_imu", std::bind(&AbotImuFilter::calibrate_callback, this,
      std::placeholders::_1, std::placeholders::_2));
    calibrated_ = load_calibration();
    if (!calibrated_ || auto_calibrate_) {
      begin_calibration();
      RCLCPP_WARN(get_logger(), "Static IMU calibration is active for %.1f seconds", calibration_duration_s_);
    }
    RCLCPP_INFO(get_logger(), "IMU filter input %s -> output %s at raw sensor rate", input_topic.c_str(), output_topic.c_str());
  }

private:
  static std::string default_calibration_path()
  {
    const char * home = std::getenv("HOME");
    return std::string(home ? home : ".") + "/.ros/imu_calibration.yaml";
  }

  bool load_calibration()
  {
    std::ifstream input(calibration_file_);
    if (!input.is_open()) {
      return false;
    }
    const std::string text((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    const std::regex acceleration_pattern(
      R"(accelerometer_bias:\s*\{\s*x:\s*([^,]+),\s*y:\s*([^,]+),\s*z:\s*([^}]+)\})");
    const std::regex gyroscope_pattern(
      R"(gyroscope_bias:\s*\{\s*x:\s*([^,]+),\s*y:\s*([^,]+),\s*z:\s*([^}]+)\})");
    std::smatch match;
    if (!std::regex_search(text, match, acceleration_pattern) || match.size() != 4) {
      return false;
    }
    for (size_t axis = 0; axis < 3; ++axis) {
      acceleration_bias_[axis] = std::stod(match[axis + 1].str());
    }
    if (!std::regex_search(text, match, gyroscope_pattern) || match.size() != 4) {
      return false;
    }
    for (size_t axis = 0; axis < 3; ++axis) {
      gyroscope_bias_[axis] = std::stod(match[axis + 1].str());
    }
    const std::regex acceleration_stdev_pattern(R"(linear_acc_stdev:\s*([^\s#]+))");
    const std::regex gyroscope_stdev_pattern(R"(angular_vel_stdev:\s*([^\s#]+))");
    auto load_stdev = [this, &text](const std::regex & pattern, double & destination,
        const char * name) {
        std::smatch stdev_match;
        if (!std::regex_search(text, stdev_match, pattern)) {
          return;
        }
        try {
          const double value = std::stod(stdev_match[1].str());
          if (std::isfinite(value) && value > 0.0) {
            destination = value;
          } else {
            RCLCPP_WARN(get_logger(), "Ignoring invalid %s in IMU calibration", name);
          }
        } catch (const std::exception &) {
          RCLCPP_WARN(get_logger(), "Ignoring invalid %s in IMU calibration", name);
        }
      };
    load_stdev(acceleration_stdev_pattern, acceleration_stdev_, "linear_acc_stdev");
    load_stdev(gyroscope_stdev_pattern, gyroscope_stdev_, "angular_vel_stdev");
    return true;
  }

  bool save_calibration(const double acceleration_stdev, const double gyroscope_stdev)
  {
    std::error_code filesystem_error;
    std::filesystem::create_directories(std::filesystem::path(calibration_file_).parent_path(), filesystem_error);
    if (filesystem_error) {
      RCLCPP_ERROR(get_logger(), "Could not create IMU calibration directory: %s", filesystem_error.message().c_str());
      return false;
    }
    std::ofstream output(calibration_file_, std::ios::out | std::ios::trunc);
    if (!output.is_open()) {
      RCLCPP_ERROR(get_logger(), "Could not write IMU calibration file %s", calibration_file_.c_str());
      return false;
    }
    output << std::fixed << std::setprecision(9)
           << "imu:\n"
           << "  accelerometer_bias: {x: " << acceleration_bias_[0]
           << ", y: " << acceleration_bias_[1] << ", z: " << acceleration_bias_[2] << "}\n"
           << "  gyroscope_bias: {x: " << gyroscope_bias_[0]
           << ", y: " << gyroscope_bias_[1] << ", z: " << gyroscope_bias_[2] << "}\n"
           << "  linear_acc_stdev: " << acceleration_stdev << "\n"
           << "  angular_vel_stdev: " << gyroscope_stdev << "\n";
    output.flush();
    return output.good();
  }

  void begin_calibration()
  {
    calibration_active_ = true;
    calibration_count_ = 0;
    acceleration_mean_.fill(0.0);
    acceleration_m2_.fill(0.0);
    gyroscope_mean_.fill(0.0);
    gyroscope_m2_.fill(0.0);
    filter_initialized_ = false;
    calibration_start_ = std::chrono::steady_clock::now();
  }

  void calibrate_callback(
    const std_srvs::srv::Empty::Request::SharedPtr,
    std_srvs::srv::Empty::Response::SharedPtr)
  {
    begin_calibration();
    RCLCPP_WARN(get_logger(), "Starting a 60-second static IMU calibration; keep the robot stationary and level");
  }

  bool collect_sample(const sensor_msgs::msg::Imu & message)
  {
    const std::array<double, 3> acceleration{{
      message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z}};
    const std::array<double, 3> angular{{
      message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z}};
    for (size_t axis = 0; axis < 3; ++axis) {
      const double existing_gyro_bias = calibrated_ ? gyroscope_bias_[axis] : 0.0;
      if (std::fabs(angular[axis] - existing_gyro_bias) > 0.15 ||
        (calibration_count_ > 0 && std::fabs(angular[axis] - gyroscope_mean_[axis]) > 0.15) ||
        (calibration_count_ > 0 && std::fabs(acceleration[axis] - acceleration_mean_[axis]) > 1.0))
      {
        calibration_active_ = false;
        RCLCPP_ERROR(get_logger(), "IMU calibration aborted: motion detected; previous calibration was kept");
        return false;
      }
    }

    ++calibration_count_;
    for (size_t axis = 0; axis < 3; ++axis) {
      const double acceleration_delta = acceleration[axis] - acceleration_mean_[axis];
      acceleration_mean_[axis] += acceleration_delta / static_cast<double>(calibration_count_);
      acceleration_m2_[axis] += acceleration_delta * (acceleration[axis] - acceleration_mean_[axis]);
      const double gyroscope_delta = angular[axis] - gyroscope_mean_[axis];
      gyroscope_mean_[axis] += gyroscope_delta / static_cast<double>(calibration_count_);
      gyroscope_m2_[axis] += gyroscope_delta * (angular[axis] - gyroscope_mean_[axis]);
    }
    if (calibration_count_ >= 20) {
      for (size_t axis = 0; axis < 3; ++axis) {
        const double acceleration_variance = acceleration_m2_[axis] / static_cast<double>(calibration_count_ - 1);
        const double angular_variance = gyroscope_m2_[axis] / static_cast<double>(calibration_count_ - 1);
        if (acceleration_variance > 0.04 || angular_variance > 0.0025) {
          calibration_active_ = false;
          RCLCPP_ERROR(get_logger(), "IMU calibration aborted: static sample variance exceeded its limit");
          return false;
        }
      }
    }

    const auto elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - calibration_start_).count();
    if (elapsed < calibration_duration_s_) {
      return true;
    }
    if (calibration_count_ < 100) {
      calibration_active_ = false;
      RCLCPP_ERROR(get_logger(), "IMU calibration aborted: only %zu samples were collected", calibration_count_);
      return false;
    }
    acceleration_bias_ = acceleration_mean_;
    acceleration_bias_[2] -= 9.81;
    gyroscope_bias_ = gyroscope_mean_;
    double acceleration_variance = 0.0;
    double gyroscope_variance = 0.0;
    for (size_t axis = 0; axis < 3; ++axis) {
      acceleration_variance = std::max(acceleration_variance,
        acceleration_m2_[axis] / static_cast<double>(calibration_count_ - 1));
      gyroscope_variance = std::max(gyroscope_variance,
        gyroscope_m2_[axis] / static_cast<double>(calibration_count_ - 1));
    }
    const double acceleration_stdev = std::max(0.005, std::sqrt(acceleration_variance));
    const double gyroscope_stdev = std::max(0.005, std::sqrt(gyroscope_variance));
    if (!save_calibration(acceleration_stdev, gyroscope_stdev)) {
      calibration_active_ = false;
      return false;
    }
    calibrated_ = true;
    calibration_active_ = false;
    acceleration_stdev_ = acceleration_stdev;
    gyroscope_stdev_ = gyroscope_stdev;
    RCLCPP_INFO(get_logger(), "60-second Welford calibration complete (%zu samples)", calibration_count_);
    return true;
  }

  void raw_callback(const sensor_msgs::msg::Imu::SharedPtr message)
  {
    if (calibration_active_) {
      collect_sample(*message);
      return;
    }
    if (!calibrated_) {
      return;
    }

    const std::array<double, 3> acceleration{{
      message->linear_acceleration.x - acceleration_bias_[0],
      message->linear_acceleration.y - acceleration_bias_[1],
      message->linear_acceleration.z - acceleration_bias_[2]}};
    const std::array<double, 3> angular{{
      message->angular_velocity.x - gyroscope_bias_[0],
      message->angular_velocity.y - gyroscope_bias_[1],
      message->angular_velocity.z - gyroscope_bias_[2]}};
    const rclcpp::Time stamp(message->header.stamp);
    double dt = filter_initialized_ ? (stamp - last_filter_stamp_).seconds() : 0.0;
    dt = std::clamp(dt, 0.001, 0.1);
    if (!filter_initialized_ || cutoff_hz_ <= 0.0) {
      filtered_acceleration_ = acceleration;
      filtered_angular_ = angular;
      filter_initialized_ = true;
    } else {
      const double omega = 2.0 * M_PI * cutoff_hz_;
      const double alpha = (omega * dt) / (1.0 + omega * dt);
      for (size_t axis = 0; axis < 3; ++axis) {
        filtered_acceleration_[axis] += alpha * (acceleration[axis] - filtered_acceleration_[axis]);
        filtered_angular_[axis] += alpha * (angular[axis] - filtered_angular_[axis]);
      }
    }
    last_filter_stamp_ = stamp;

    sensor_msgs::msg::Imu output = *message;
    output.header.frame_id = frame_id_;
    output.orientation_covariance[0] = -1.0;
    output.linear_acceleration.x = filtered_acceleration_[0];
    output.linear_acceleration.y = filtered_acceleration_[1];
    output.linear_acceleration.z = filtered_acceleration_[2];
    output.angular_velocity.x = filtered_angular_[0];
    output.angular_velocity.y = filtered_angular_[1];
    output.angular_velocity.z = filtered_angular_[2];
    output.linear_acceleration_covariance.fill(0.0);
    output.angular_velocity_covariance.fill(0.0);
    const double acc_variance = acceleration_stdev_ * acceleration_stdev_;
    const double gyro_variance = gyroscope_stdev_ * gyroscope_stdev_;
    output.linear_acceleration_covariance[0] = acc_variance;
    output.linear_acceleration_covariance[4] = acc_variance;
    output.linear_acceleration_covariance[8] = acc_variance;
    output.angular_velocity_covariance[0] = gyro_variance;
    output.angular_velocity_covariance[4] = gyro_variance;
    output.angular_velocity_covariance[8] = gyro_variance;
    publisher_->publish(output);
  }

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr service_;
  std::string frame_id_{"base_imu"};
  std::string calibration_file_;
  double calibration_duration_s_{60.0};
  double cutoff_hz_{25.0};
  double acceleration_stdev_{0.05};
  double gyroscope_stdev_{0.02};
  bool auto_calibrate_{true};
  bool calibrated_{false};
  bool calibration_active_{false};
  bool filter_initialized_{false};
  size_t calibration_count_{0};
  std::chrono::steady_clock::time_point calibration_start_{};
  rclcpp::Time last_filter_stamp_{0, 0, RCL_ROS_TIME};
  std::array<double, 3> acceleration_bias_{{0.0, 0.0, 0.0}};
  std::array<double, 3> gyroscope_bias_{{0.0, 0.0, 0.0}};
  std::array<double, 3> acceleration_mean_{{0.0, 0.0, 0.0}};
  std::array<double, 3> acceleration_m2_{{0.0, 0.0, 0.0}};
  std::array<double, 3> gyroscope_mean_{{0.0, 0.0, 0.0}};
  std::array<double, 3> gyroscope_m2_{{0.0, 0.0, 0.0}};
  std::array<double, 3> filtered_acceleration_{{0.0, 0.0, 0.0}};
  std::array<double, 3> filtered_angular_{{0.0, 0.0, 0.0}};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AbotImuFilter>());
  rclcpp::shutdown();
  return 0;
}

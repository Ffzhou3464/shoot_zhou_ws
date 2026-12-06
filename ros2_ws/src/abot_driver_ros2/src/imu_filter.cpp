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
#include <utility>

#include "nav_msgs/msg/odometry.hpp"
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
    startup_gyro_calibration_s_ = declare_parameter<double>("startup_gyro_calibration_s", 3.0);
    cutoff_hz_ = declare_parameter<double>("cutoff_hz", 25.0);
    auto_calibrate_ = declare_parameter<bool>("perform_calibration", true);
    zupt_enabled_ = declare_parameter<bool>("zupt_enabled", true);
    zupt_hold_s_ = declare_parameter<double>("zupt_hold_s", 1.0);
    const auto wheel_odom_topic = declare_parameter<std::string>("wheel_odom_topic", "/wheel_odom");
    calibration_file_ = declare_parameter<std::string>("calibration_file", default_calibration_path());
    if (calibration_duration_s_ <= 0.0 || startup_gyro_calibration_s_ < 0.0 ||
      cutoff_hz_ < 0.0 || zupt_hold_s_ <= 0.0)
    {
      throw std::invalid_argument(
              "calibration_duration_s and zupt_hold_s must be positive; startup_gyro_calibration_s and cutoff_hz non-negative");
    }
    publisher_ = create_publisher<sensor_msgs::msg::Imu>(output_topic, 50);
    subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      input_topic, 50, std::bind(&AbotImuFilter::raw_callback, this, std::placeholders::_1));
    wheel_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      wheel_odom_topic, 50, std::bind(&AbotImuFilter::wheel_callback, this, std::placeholders::_1));
    service_ = create_service<std_srvs::srv::Empty>(
      "/imu/calibrate_imu", std::bind(&AbotImuFilter::calibrate_callback, this,
      std::placeholders::_1, std::placeholders::_2));
    calibrated_ = load_calibration();
    if (!calibrated_ || auto_calibrate_) {
      begin_calibration();
      RCLCPP_WARN(get_logger(), "Static IMU calibration is active for %.1f seconds", calibration_duration_s_);
    } else {
      base_gyroscope_bias_ = gyroscope_bias_;
      if (startup_gyro_calibration_s_ > 0.0) {
        begin_startup_gyro_trim();
        RCLCPP_INFO(
          get_logger(), "Startup static gyro zeroing active for %.1f seconds",
          startup_gyro_calibration_s_);
      }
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

  struct StaticWindow
  {
    size_t count{0};
    std::chrono::steady_clock::time_point start_time{};
    std::array<double, 3> acc_mean{{0.0, 0.0, 0.0}};
    std::array<double, 3> acc_m2{{0.0, 0.0, 0.0}};
    std::array<double, 3> gyro_mean{{0.0, 0.0, 0.0}};
    std::array<double, 3> gyro_m2{{0.0, 0.0, 0.0}};

    void reset()
    {
      count = 0;
      acc_mean.fill(0.0);
      acc_m2.fill(0.0);
      gyro_mean.fill(0.0);
      gyro_m2.fill(0.0);
      start_time = std::chrono::steady_clock::now();
    }

    bool push(
      const std::array<double, 3> & acc, const std::array<double, 3> & gyro,
      const std::array<double, 3> & ref_gyro_bias, const char * & abort_reason)
    {
      for (size_t axis = 0; axis < 3; ++axis) {
        if (std::fabs(gyro[axis] - ref_gyro_bias[axis]) > 0.15 ||
          (count > 0 && std::fabs(gyro[axis] - gyro_mean[axis]) > 0.15) ||
          (count > 0 && std::fabs(acc[axis] - acc_mean[axis]) > 1.5))
        {
          abort_reason = "motion detected";
          return false;
        }
      }
      if (count == 0) {
        start_time = std::chrono::steady_clock::now();
      }
      ++count;
      for (size_t axis = 0; axis < 3; ++axis) {
        const double acc_delta = acc[axis] - acc_mean[axis];
        acc_mean[axis] += acc_delta / static_cast<double>(count);
        acc_m2[axis] += acc_delta * (acc[axis] - acc_mean[axis]);
        const double gyro_delta = gyro[axis] - gyro_mean[axis];
        gyro_mean[axis] += gyro_delta / static_cast<double>(count);
        gyro_m2[axis] += gyro_delta * (gyro[axis] - gyro_mean[axis]);
      }
      if (count >= 20) {
        for (size_t axis = 0; axis < 3; ++axis) {
          const double acc_var = acc_m2[axis] / static_cast<double>(count - 1);
          const double gyro_var = gyro_m2[axis] / static_cast<double>(count - 1);
          if (acc_var > 0.04 || gyro_var > 0.0025) {
            abort_reason = "static sample variance exceeded its limit";
            return false;
          }
        }
      }
      return true;
    }

    double elapsed_s() const
    {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
    }

    std::pair<double, double> max_variances() const
    {
      double max_acc_var = 0.0;
      double max_gyro_var = 0.0;
      const double denom = static_cast<double>(std::max<size_t>(1, count - 1));
      for (size_t axis = 0; axis < 3; ++axis) {
        max_acc_var = std::max(max_acc_var, acc_m2[axis] / denom);
        max_gyro_var = std::max(max_gyro_var, gyro_m2[axis] / denom);
      }
      return {max_acc_var, max_gyro_var};
    }
  };

  void begin_calibration()
  {
    calibration_active_ = true;
    startup_gyro_active_ = false;
    filter_initialized_ = false;
    has_prev_raw_acc_ = false;
    stationary_s_ = 0.0;
    last_stationary_check_ = {};
    static_window_.reset();
  }

  void begin_startup_gyro_trim()
  {
    startup_gyro_active_ = true;
    filter_initialized_ = false;
    has_prev_raw_acc_ = false;
    stationary_s_ = 0.0;
    last_stationary_check_ = {};
    static_window_.reset();
  }

  void wheel_callback(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    const auto & tw = message->twist.twist;
    wheel_moving_ = std::hypot(tw.linear.x, tw.linear.y) >= 0.005 || std::abs(tw.angular.z) >= 0.005;
    wheel_received_ = true;
    last_wheel_time_ = std::chrono::steady_clock::now();
  }

  bool is_wheel_still(const std::chrono::steady_clock::time_point now) const
  {
    return wheel_received_ &&
      (now - last_wheel_time_) <= std::chrono::milliseconds(400) &&
      !wheel_moving_;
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
    const std::array<double, 3> zero_bias{{0.0, 0.0, 0.0}};
    const char * abort_reason = nullptr;
    if (!static_window_.push(
        acceleration, angular, calibrated_ ? gyroscope_bias_ : zero_bias, abort_reason))
    {
      calibration_active_ = false;
      RCLCPP_ERROR(get_logger(), "IMU calibration aborted: %s; previous calibration was kept", abort_reason);
      return false;
    }
    if (static_window_.elapsed_s() < calibration_duration_s_) {
      return true;
    }
    if (static_window_.count < 100) {
      calibration_active_ = false;
      RCLCPP_ERROR(get_logger(), "IMU calibration aborted: only %zu samples were collected", static_window_.count);
      return false;
    }
    acceleration_bias_ = static_window_.acc_mean;
    acceleration_bias_[2] -= 9.81;
    gyroscope_bias_ = static_window_.gyro_mean;
    base_gyroscope_bias_ = gyroscope_bias_;
    const auto [acceleration_variance, gyroscope_variance] = static_window_.max_variances();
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
    RCLCPP_INFO(get_logger(), "60-second Welford calibration complete (%zu samples)", static_window_.count);
    return true;
  }

  bool collect_startup_gyro(const sensor_msgs::msg::Imu & message)
  {
    const std::array<double, 3> acceleration{{
      message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z}};
    const std::array<double, 3> angular{{
      message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z}};
    const char * abort_reason = nullptr;
    if ((wheel_received_ && wheel_moving_) ||
      !static_window_.push(acceleration, angular, base_gyroscope_bias_, abort_reason))
    {
      startup_gyro_active_ = false;
      gyroscope_bias_ = base_gyroscope_bias_;
      RCLCPP_WARN(
        get_logger(), "Startup gyro zeroing skipped (%s); keeping saved calibration",
        wheel_moving_ ? "wheel motion detected" : abort_reason);
      return false;
    }
    if (static_window_.elapsed_s() < startup_gyro_calibration_s_) {
      return true;
    }
    startup_gyro_active_ = false;
    if (static_window_.count < 20) {
      gyroscope_bias_ = base_gyroscope_bias_;
      RCLCPP_WARN(
        get_logger(), "Startup gyro zeroing skipped (%zu samples); keeping saved calibration",
        static_window_.count);
      return false;
    }
    gyroscope_bias_ = static_window_.gyro_mean;
    base_gyroscope_bias_ = gyroscope_bias_;
    RCLCPP_INFO(
      get_logger(), "Startup %.1fs gyro zeroing complete (%zu samples): bias=(%.6f, %.6f, %.6f)",
      startup_gyro_calibration_s_, static_window_.count,
      gyroscope_bias_[0], gyroscope_bias_[1], gyroscope_bias_[2]);
    return false;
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
    if (startup_gyro_active_ && collect_startup_gyro(*message)) {
      return;
    }

    const auto steady_now = std::chrono::steady_clock::now();
    const std::array<double, 3> raw_acc{{
      message->linear_acceleration.x, message->linear_acceleration.y, message->linear_acceleration.z}};
    const std::array<double, 3> raw_gyro{{
      message->angular_velocity.x, message->angular_velocity.y, message->angular_velocity.z}};

    double acc_step = 0.0;
    if (has_prev_raw_acc_) {
      for (size_t axis = 0; axis < 3; ++axis) {
        acc_step = std::max(acc_step, std::fabs(raw_acc[axis] - prev_raw_acc_[axis]));
      }
    }
    prev_raw_acc_ = raw_acc;
    has_prev_raw_acc_ = true;

    double gyro_residual_max = 0.0;
    for (size_t axis = 0; axis < 3; ++axis) {
      gyro_residual_max = std::max(gyro_residual_max, std::fabs(raw_gyro[axis] - gyroscope_bias_[axis]));
    }

    const bool imu_quiet = gyro_residual_max < 0.012 && acc_step < 1.5;
    const bool stationary_now = zupt_enabled_ && is_wheel_still(steady_now) && imu_quiet;
    double wall_dt = 0.0;
    if (last_stationary_check_ != std::chrono::steady_clock::time_point{}) {
      wall_dt = std::clamp(
        std::chrono::duration<double>(steady_now - last_stationary_check_).count(), 0.0, 0.2);
    }
    last_stationary_check_ = steady_now;
    if (stationary_now) {
      stationary_s_ += wall_dt;
    } else {
      stationary_s_ = 0.0;
    }

    const bool zupt_locked = zupt_enabled_ && stationary_s_ >= zupt_hold_s_;
    if (zupt_locked && wall_dt > 0.0) {
      const double alpha_bias = wall_dt / (2.5 + wall_dt);
      for (size_t axis = 0; axis < 3; ++axis) {
        const double updated = gyroscope_bias_[axis] + alpha_bias * (raw_gyro[axis] - gyroscope_bias_[axis]);
        gyroscope_bias_[axis] = std::clamp(
          updated, base_gyroscope_bias_[axis] - 0.025, base_gyroscope_bias_[axis] + 0.025);
      }
    }

    const std::array<double, 3> acceleration{{
      raw_acc[0] - acceleration_bias_[0],
      raw_acc[1] - acceleration_bias_[1],
      raw_acc[2] - acceleration_bias_[2]}};
    const std::array<double, 3> angular{{
      raw_gyro[0] - gyroscope_bias_[0],
      raw_gyro[1] - gyroscope_bias_[1],
      raw_gyro[2] - gyroscope_bias_[2]}};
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
    if (zupt_locked) {
      for (size_t axis = 0; axis < 3; ++axis) {
        if (std::fabs(angular[axis]) < 0.0020) {
          filtered_angular_[axis] = 0.0;
        }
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
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_subscription_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr service_;
  std::string frame_id_{"base_imu"};
  std::string calibration_file_;
  double calibration_duration_s_{60.0};
  double startup_gyro_calibration_s_{3.0};
  double cutoff_hz_{25.0};
  double zupt_hold_s_{1.0};
  double acceleration_stdev_{0.05};
  double gyroscope_stdev_{0.02};
  bool auto_calibrate_{true};
  bool zupt_enabled_{true};
  bool calibrated_{false};
  bool calibration_active_{false};
  bool startup_gyro_active_{false};
  bool filter_initialized_{false};
  bool wheel_received_{false};
  bool wheel_moving_{false};
  bool has_prev_raw_acc_{false};
  double stationary_s_{0.0};
  StaticWindow static_window_{};
  std::chrono::steady_clock::time_point last_wheel_time_{};
  std::chrono::steady_clock::time_point last_stationary_check_{};
  rclcpp::Time last_filter_stamp_{0, 0, RCL_ROS_TIME};
  std::array<double, 3> acceleration_bias_{{0.0, 0.0, 0.0}};
  std::array<double, 3> gyroscope_bias_{{0.0, 0.0, 0.0}};
  std::array<double, 3> base_gyroscope_bias_{{0.0, 0.0, 0.0}};
  std::array<double, 3> prev_raw_acc_{{0.0, 0.0, 0.0}};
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

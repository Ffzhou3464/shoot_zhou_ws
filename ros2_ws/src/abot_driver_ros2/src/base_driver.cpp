#include "abot_driver_ros2/simple_dataframe.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"

using namespace std::chrono_literals;

class AbotBaseDriver final : public rclcpp::Node
{
public:
  AbotBaseDriver() : Node("abot_base_driver")
  {
    const auto port = declare_parameter<std::string>("serial_port", "/dev/abot");
    const auto baud = declare_parameter<int>("baud_rate", 921600);
    wheel_diameter_ = declare_parameter<int>("wheel_diameter", 97);
    wheel_track_ = declare_parameter<int>("wheel_track", 225);
    encoder_resolution_ = declare_parameter<int>("encoder_resolution", 3960);
    imu_type_ = declare_parameter<int>("imu_type", 69);
    const auto cmd_last_time_ms = declare_parameter<int>("cmd_last_time", 250);
    imu_divider_parameter_ = declare_parameter<int>("imu_divider", 1);
    max_speed_x_ = declare_parameter<int>("max_v_liner_x", 250);
    max_speed_y_ = declare_parameter<int>("max_v_liner_y", 250);
    max_speed_z_ = declare_parameter<int>("max_v_angular_z", 600);
    max_accel_x_ = declare_parameter<double>("max_accel_x", 150.0);
    max_accel_y_ = declare_parameter<double>("max_accel_y", 150.0);
    max_accel_z_ = declare_parameter<double>("max_accel_z", 300.0);
    max_decel_x_ = declare_parameter<double>("max_decel_x", 200.0);
    max_decel_y_ = declare_parameter<double>("max_decel_y", 200.0);
    max_decel_z_ = declare_parameter<double>("max_decel_z", 350.0);
    const auto rate = declare_parameter<double>("control_rate", 50.0);
    const auto cmd_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const auto odom_topic = declare_parameter<std::string>("wheel_odom_topic", "/wheel_odom");
    const auto odom_frame = declare_parameter<std::string>("odom_frame", "odom");
    const auto base_frame = declare_parameter<std::string>("base_frame", "base_footprint");
    if (rate <= 0.0 || cmd_last_time_ms <= 0 || imu_divider_parameter_ <= 0) {
      throw std::invalid_argument("control_rate, cmd_last_time, and imu_divider must be positive");
    }
    command_timeout_ = std::chrono::milliseconds(cmd_last_time_ms);

    std::string error;
    if (!serial_.open(port, static_cast<unsigned int>(baud), error)) {
      RCLCPP_FATAL(get_logger(), "Base serial initialization failed: %s", error.c_str());
      throw std::runtime_error(error);
    }
    RCLCPP_INFO(get_logger(), "Connected to base serial port %s at %ld baud", port.c_str(), baud);

    parameter_.fields.wheel_diameter = static_cast<uint16_t>(wheel_diameter_);
    parameter_.fields.wheel_track = static_cast<uint16_t>(wheel_track_);
    parameter_.fields.encoder_resolution = static_cast<uint16_t>(encoder_resolution_);
    parameter_.fields.imu_type = static_cast<uint8_t>(imu_type_);
    parameter_.fields.max_v_liner_x = static_cast<uint16_t>(max_speed_x_);
    parameter_.fields.max_v_liner_y = static_cast<uint16_t>(max_speed_y_);
    parameter_.fields.max_v_angular_z = static_cast<uint16_t>(max_speed_z_);
    startup_exchange();

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, 50);
    raw_imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data_raw", 50);
    mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>("/imu/mag_raw", 10);
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_topic, 50, std::bind(&AbotBaseDriver::command_callback, this, std::placeholders::_1));
    odom_frame_ = odom_frame;
    base_frame_ = base_frame;
    last_ramp_time_ = now();
    last_command_time_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), std::bind(&AbotBaseDriver::control_cycle, this));
    RCLCPP_INFO(get_logger(), "Base driver subscribed to %s; publishing raw wheel odometry on %s at %.1f Hz",
      cmd_topic.c_str(), odom_topic.c_str(), rate);
  }

private:
  void startup_exchange()
  {
    abot_driver_ros2::Frame response;
    if (serial_.transact(abot_driver_ros2::ID_GET_VERSION, response, 150) &&
      response.payload.size() >= sizeof(abot_driver_ros2::RobotFirmware))
    {
      abot_driver_ros2::RobotFirmware firmware{};
      std::memcpy(&firmware, response.payload.data(), sizeof(firmware));
      RCLCPP_INFO(get_logger(), "Base firmware: %.16s, built %.16s", firmware.version, firmware.build_time);
    } else {
      RCLCPP_WARN(get_logger(), "Firmware query timed out; continuing with configured protocol parameters");
    }
    if (!serial_.transact(
        abot_driver_ros2::ID_SET_ROBOT_PARAMETER,
        reinterpret_cast<const uint8_t *>(&parameter_), sizeof(parameter_), response, 150))
    {
      RCLCPP_WARN(get_logger(), "Robot parameter write did not receive a serial response");
    }
    if (!serial_.transact(abot_driver_ros2::ID_INIT_ODOM, response, 150)) {
      RCLCPP_WARN(get_logger(), "Odometer initialization did not receive a serial response");
    }
  }

  void command_callback(const geometry_msgs::msg::Twist::SharedPtr message)
  {
    target_x_ = std::clamp(message->linear.x * 100.0, -static_cast<double>(max_speed_x_), static_cast<double>(max_speed_x_));
    target_y_ = std::clamp(message->linear.y * 100.0, -static_cast<double>(max_speed_y_), static_cast<double>(max_speed_y_));
    target_z_ = std::clamp(message->angular.z * 100.0, -static_cast<double>(max_speed_z_), static_cast<double>(max_speed_z_));
    last_command_time_ = std::chrono::steady_clock::now();
  }

  static double ramp_axis(double target, double current, double acceleration, double deceleration, double dt)
  {
    const bool slowing = std::abs(target) < std::abs(current) || target * current < 0.0;
    const double step = (slowing ? deceleration : acceleration) * dt;
    const double difference = target - current;
    if (std::abs(difference) <= step) {
      return target;
    }
    return current + (difference > 0.0 ? step : -step);
  }

  void control_cycle()
  {
    const auto steady_now = std::chrono::steady_clock::now();
    if (steady_now - last_command_time_ > command_timeout_) {
      target_x_ = 0.0;
      target_y_ = 0.0;
      target_z_ = 0.0;
    }
    const auto stamp = now();
    double dt = (stamp - last_ramp_time_).seconds();
    if (dt < 0.02) {
      return;
    }
    dt = std::min(dt, 0.10);
    last_ramp_time_ = stamp;
    current_x_ = ramp_axis(target_x_, current_x_, max_accel_x_, max_decel_x_, dt);
    current_y_ = ramp_axis(target_y_, current_y_, max_accel_y_, max_decel_y_, dt);
    current_z_ = ramp_axis(target_z_, current_z_, max_accel_z_, max_decel_z_, dt);

    const abot_driver_ros2::RobotVelocity velocity{
      static_cast<int16_t>(current_x_), static_cast<int16_t>(current_y_), static_cast<int16_t>(current_z_)};
    if (velocity.linear_x != last_sent_velocity_.linear_x ||
      velocity.linear_y != last_sent_velocity_.linear_y ||
      velocity.angular_z != last_sent_velocity_.angular_z ||
      velocity.linear_x != 0 || velocity.linear_y != 0 || velocity.angular_z != 0)
    {
      abot_driver_ros2::Frame response;
      if (!serial_.transact(
          abot_driver_ros2::ID_SET_VELOCITY,
          reinterpret_cast<const uint8_t *>(&velocity), sizeof(velocity), response, 60))
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Base velocity command response timed out");
      }
      last_sent_velocity_ = velocity;
    }

    abot_driver_ros2::Frame odom_response;
    if (serial_.transact(abot_driver_ros2::ID_GET_ODOM, odom_response, 60) &&
      odom_response.id == abot_driver_ros2::ID_GET_ODOM &&
      odom_response.payload.size() >= sizeof(abot_driver_ros2::RobotOdometry))
    {
      const auto odometry_stamp = now();
      std::memcpy(&odometry_, odom_response.payload.data(), sizeof(odometry_));
      publish_odometry(odometry_stamp);
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Base odometry response timed out or was malformed");
    }

    if (imu_type_ == 69 && ++imu_divider_ >= imu_divider_parameter_) {
      imu_divider_ = 0;
      read_and_publish_imu();
    }
  }

  void publish_odometry(const rclcpp::Time & stamp)
  {
    const double yaw = odometry_.yaw * 0.01;
    nav_msgs::msg::Odometry message;
    message.header.stamp = stamp;
    message.header.frame_id = odom_frame_;
    message.child_frame_id = base_frame_;
    message.pose.pose.position.x = odometry_.x * 0.01;
    message.pose.pose.position.y = odometry_.y * 0.01;
    message.pose.pose.orientation.z = std::sin(yaw * 0.5);
    message.pose.pose.orientation.w = std::cos(yaw * 0.5);
    message.twist.twist.linear.x = odometry_.linear_x * 0.01;
    message.twist.twist.linear.y = odometry_.linear_y * 0.01;
    message.twist.twist.angular.z = odometry_.angular_z * 0.01;
    message.pose.covariance[0] = 2e-3;
    message.pose.covariance[7] = 2e-3;
    message.pose.covariance[35] = 2e3;
    message.twist.covariance[0] = 2e-3;
    message.twist.covariance[7] = 2e-3;
    message.twist.covariance[35] = 2e3;
    odom_pub_->publish(message);
  }

  void read_and_publish_imu()
  {
    abot_driver_ros2::Frame response;
    if (!serial_.transact(abot_driver_ros2::ID_GET_IMU_DATA, response, 60) ||
      response.id != abot_driver_ros2::ID_GET_IMU_DATA || response.payload.size() < sizeof(float) * 9)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Base IMU response timed out or was malformed");
      return;
    }
    std::array<float, 9> raw{};
    std::memcpy(raw.data(), response.payload.data(), sizeof(raw));
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = now();
    imu.header.frame_id = "base_imu";
    imu.orientation_covariance[0] = -1.0;
    imu.linear_acceleration.x = raw[0];
    imu.linear_acceleration.y = raw[1];
    imu.linear_acceleration.z = raw[2];
    imu.angular_velocity.x = raw[3];
    imu.angular_velocity.y = raw[4];
    imu.angular_velocity.z = raw[5];
    raw_imu_pub_->publish(imu);

    sensor_msgs::msg::MagneticField magnetic;
    magnetic.header = imu.header;
    magnetic.magnetic_field.x = raw[6] * 1e-7;
    magnetic.magnetic_field.y = raw[7] * 1e-7;
    magnetic.magnetic_field.z = raw[8] * 1e-7;
    mag_pub_->publish(magnetic);
  }

  abot_driver_ros2::SimpleDataframe serial_;
  abot_driver_ros2::RobotParameter parameter_{};
  abot_driver_ros2::RobotOdometry odometry_{};
  abot_driver_ros2::RobotVelocity last_sent_velocity_{};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr raw_imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time last_ramp_time_{0, 0, RCL_ROS_TIME};
  std::chrono::steady_clock::time_point last_command_time_{};
  std::chrono::milliseconds command_timeout_{250};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_footprint"};
  int wheel_diameter_{97}, wheel_track_{225}, encoder_resolution_{3960}, imu_type_{69};
  int max_speed_x_{250}, max_speed_y_{250}, max_speed_z_{600};
  int imu_divider_{0};
  int imu_divider_parameter_{1};
  double max_accel_x_{150.0}, max_accel_y_{150.0}, max_accel_z_{300.0};
  double max_decel_x_{200.0}, max_decel_y_{200.0}, max_decel_z_{350.0};
  double target_x_{0.0}, target_y_{0.0}, target_z_{0.0};
  double current_x_{0.0}, current_y_{0.0}, current_z_{0.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<AbotBaseDriver>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("abot_base_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

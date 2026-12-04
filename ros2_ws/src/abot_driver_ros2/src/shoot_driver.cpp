#include "abot_driver_ros2/serial_frame.hpp"

#include <array>
#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class AbotShootDriver final : public rclcpp::Node
{
public:
  AbotShootDriver() : Node("abot_shoot_driver")
  {
    fire_pulse_ms_ = declare_parameter<int>("fire_pulse_ms", 180);
    if (fire_pulse_ms_ < 1 || fire_pulse_ms_ > 2000) {
      throw std::invalid_argument("fire_pulse_ms must be between 1 and 2000");
    }
    cooldown_ms_ = declare_parameter<int>("cooldown_ms", 600);
    if (cooldown_ms_ < 0 || cooldown_ms_ > 5000) {
      throw std::invalid_argument("cooldown_ms must be between 0 and 5000");
    }
    const auto port = declare_parameter<std::string>("serial_port", "/dev/shoot");
    const auto baud = declare_parameter<int>("baud_rate", 9600);
    std::string error;
    if (!serial_.open_port(port, static_cast<unsigned int>(baud), error)) {
      RCLCPP_FATAL(get_logger(), "Shooter serial initialization failed: %s", error.c_str());
      throw std::runtime_error(error);
    }
    if (!serial_.write_bytes(stop_command_)) {
      RCLCPP_WARN(get_logger(), "Failed writing initial stop-shoot serial frame during startup");
    }
    subscription_ = create_subscription<std_msgs::msg::String>(
      "/shoot", 10, std::bind(&AbotShootDriver::shoot_callback, this, std::placeholders::_1));
    timer_ = create_wall_timer(10ms, std::bind(&AbotShootDriver::advance_shot, this));
    RCLCPP_INFO(get_logger(), "Shooter driver ready on %s at %ld baud (fire_pulse_ms=%d, cooldown_ms=%d)",
      port.c_str(), baud, fire_pulse_ms_, cooldown_ms_);
  }

  ~AbotShootDriver() override
  {
    timer_.reset();
    if (!serial_.write_bytes(stop_command_)) {
      RCLCPP_ERROR(get_logger(), "Failed writing stop-shoot serial frame during shutdown");
    }
  }

private:
  void shoot_callback(const std_msgs::msg::String::SharedPtr message)
  {
    if (busy_) {
      RCLCPP_WARN(get_logger(), "Ignoring shooter request while a shot is in progress");
      return;
    }
    if (!message->data.empty()) {
      busy_ = true;
      stage_ = 1;
      stage_time_ = std::chrono::steady_clock::now();
      RCLCPP_INFO(get_logger(), "Received /shoot payload: %s", message->data.c_str());
      if (!serial_.write_bytes(start_command_)) {
        busy_ = false;
        stage_ = 0;
        RCLCPP_ERROR(get_logger(), "Failed writing start-shoot serial frame");
      }
    }
  }

  void advance_shot()
  {
    if (!busy_) {
      return;
    }
    const auto elapsed = std::chrono::steady_clock::now() - stage_time_;
    if (stage_ == 1 && elapsed >= std::chrono::milliseconds(fire_pulse_ms_)) {
      if (!serial_.write_bytes(stop_command_)) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 500,
          "Failed writing stop-shoot serial frame; retrying");
        return;
      }
      stage_ = 2;
      stage_time_ = std::chrono::steady_clock::now();
    } else if (stage_ == 2 && elapsed >= std::chrono::milliseconds(cooldown_ms_)) {
      busy_ = false;
      stage_ = 0;
      RCLCPP_INFO(get_logger(), "Single shot sequence completed");
    }
  }

  abot_driver_ros2::SerialFrame serial_;
  const std::array<uint8_t, 8> start_command_{{0x55, 0x01, 0x12, 0x00, 0x00, 0x00, 0x01, 0x69}};
  const std::array<uint8_t, 8> stop_command_{{0x55, 0x01, 0x11, 0x00, 0x00, 0x00, 0x01, 0x68}};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::chrono::steady_clock::time_point stage_time_{};
  int fire_pulse_ms_{180};
  int cooldown_ms_{600};
  int stage_{0};
  bool busy_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<AbotShootDriver>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("abot_shoot_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

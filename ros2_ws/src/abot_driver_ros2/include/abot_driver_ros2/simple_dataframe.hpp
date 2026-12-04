#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace abot_driver_ros2
{

enum MessageId : uint8_t
{
  ID_GET_VERSION = 0,
  ID_SET_ROBOT_PARAMETER = 1,
  ID_GET_ROBOT_PARAMETER = 2,
  ID_INIT_ODOM = 3,
  ID_SET_VELOCITY = 4,
  ID_GET_ODOM = 5,
  ID_GET_PID_DATA = 6,
  ID_GET_IMU_DATA = 7,
  ID_MESSAGE_MAX
};

#pragma pack(push, 1)
struct RobotParameterFields
{
  uint16_t wheel_diameter{97};
  uint16_t wheel_track{225};
  uint16_t encoder_resolution{3960};
  uint8_t do_pid_interval{10};
  uint16_t kp{280};
  uint16_t ki{2200};
  uint16_t kd{5};
  uint16_t ko{10};
  uint16_t cmd_last_time{250};
  uint16_t max_v_liner_x{250};
  uint16_t max_v_liner_y{250};
  uint16_t max_v_angular_z{600};
  uint8_t imu_type{69};
};

struct RobotParameter
{
  RobotParameterFields fields{};
  uint8_t reserved[64 - sizeof(RobotParameterFields)]{};
};

struct RobotVelocity
{
  int16_t linear_x;
  int16_t linear_y;
  int16_t angular_z;
};

struct RobotOdometry
{
  int16_t linear_x;
  int16_t linear_y;
  int16_t angular_z;
  int32_t x;
  int32_t y;
  int16_t yaw;
};

struct RobotFirmware
{
  char version[16];
  char build_time[16];
};
#pragma pack(pop)

static_assert(sizeof(RobotParameter) == 64, "simple_dataframe parameter size changed");
static_assert(sizeof(RobotVelocity) == 6, "simple_dataframe velocity size changed");
static_assert(sizeof(RobotOdometry) == 16, "simple_dataframe odometry size changed");
static_assert(sizeof(RobotFirmware) == 32, "simple_dataframe firmware size changed");

struct Frame
{
  uint8_t id{0};
  std::array<uint8_t, 255> payload{};
  size_t payload_size{0};
};

class SimpleDataframe
{
public:
  SimpleDataframe() = default;
  ~SimpleDataframe();
  SimpleDataframe(const SimpleDataframe &) = delete;
  SimpleDataframe & operator=(const SimpleDataframe &) = delete;

  bool open(const std::string & port, unsigned int baud_rate, std::string & error);
  bool transact(uint8_t id, const uint8_t * data, size_t length, Frame & response, int timeout_ms);
  bool transact(uint8_t id, Frame & response, int timeout_ms)
  {
    return transact(id, nullptr, 0, response, timeout_ms);
  }
  bool write_frame(uint8_t id, const uint8_t * data, size_t length);
  bool flush();
  bool is_open() const { return fd_ >= 0; }

private:
  bool read_frame(uint8_t expected_id, Frame & response, int timeout_ms);
  int fd_{-1};
};

}  // namespace abot_driver_ros2

#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace abot_driver_ros2
{

class SerialFrame
{
public:
  ~SerialFrame() { close_port(); }
  bool open_port(const std::string & path, unsigned int baud, std::string & error);
  void close_port();
  bool write_bytes(const std::array<uint8_t, 8> & bytes);

private:
  int fd_{-1};
};

}  // namespace abot_driver_ros2

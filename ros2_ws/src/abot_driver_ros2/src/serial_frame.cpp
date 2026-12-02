#include "abot_driver_ros2/serial_frame.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace abot_driver_ros2
{

bool SerialFrame::open_port(const std::string & path, unsigned int baud, std::string & error)
{
  if (baud != 9600) {
    error = "The migrated shoot controller protocol requires 9600 baud";
    return false;
  }
  fd_ = ::open(path.c_str(), O_WRONLY | O_NOCTTY | O_CLOEXEC);
  if (fd_ < 0) {
    error = "open " + path + ": " + std::strerror(errno);
    return false;
  }
  termios options{};
  if (tcgetattr(fd_, &options) != 0) {
    error = "tcgetattr: " + std::string(std::strerror(errno));
    close_port();
    return false;
  }
  cfmakeraw(&options);
  options.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
  options.c_cflag |= CS8 | CLOCAL | CREAD;
  options.c_cc[VMIN] = 0;
  options.c_cc[VTIME] = 0;
  if (cfsetispeed(&options, B9600) != 0 || cfsetospeed(&options, B9600) != 0 ||
    tcsetattr(fd_, TCSANOW, &options) != 0)
  {
    error = "configure shoot serial port: " + std::string(std::strerror(errno));
    close_port();
    return false;
  }
  return true;
}

void SerialFrame::close_port()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SerialFrame::write_bytes(const std::array<uint8_t, 8> & bytes)
{
  if (fd_ < 0) {
    return false;
  }
  size_t offset = 0;
  while (offset < bytes.size()) {
    const auto count = ::write(fd_, bytes.data() + offset, bytes.size() - offset);
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count <= 0) {
      return false;
    }
    offset += static_cast<size_t>(count);
  }
  return true;
}

}  // namespace abot_driver_ros2

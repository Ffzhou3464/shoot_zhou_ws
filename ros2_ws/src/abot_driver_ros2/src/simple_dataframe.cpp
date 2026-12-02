#include "abot_driver_ros2/simple_dataframe.hpp"

#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace abot_driver_ros2
{
namespace
{

bool baud_constant(unsigned int baud, speed_t & speed)
{
  switch (baud) {
    case 9600: speed = B9600; return true;
    case 19200: speed = B19200; return true;
    case 38400: speed = B38400; return true;
    case 57600: speed = B57600; return true;
    case 115200: speed = B115200; return true;
    case 230400: speed = B230400; return true;
    case 460800: speed = B460800; return true;
    case 921600: speed = B921600; return true;
    default: return false;
  }
}

}  // namespace

SimpleDataframe::~SimpleDataframe()
{
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

bool SimpleDataframe::open(const std::string & port, unsigned int baud_rate, std::string & error)
{
  speed_t speed{};
  if (!baud_constant(baud_rate, speed)) {
    error = "Unsupported baud rate: " + std::to_string(baud_rate);
    return false;
  }
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (fd_ < 0) {
    error = "open " + port + ": " + std::strerror(errno);
    return false;
  }
  termios options{};
  if (tcgetattr(fd_, &options) != 0) {
    error = "tcgetattr: " + std::string(std::strerror(errno));
    ::close(fd_);
    fd_ = -1;
    return false;
  }
  cfmakeraw(&options);
  options.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
  options.c_cflag |= CS8 | CLOCAL | CREAD;
  options.c_cc[VMIN] = 0;
  options.c_cc[VTIME] = 0;
  if (cfsetispeed(&options, speed) != 0 || cfsetospeed(&options, speed) != 0 ||
    tcsetattr(fd_, TCSANOW, &options) != 0)
  {
    error = "configure serial port: " + std::string(std::strerror(errno));
    ::close(fd_);
    fd_ = -1;
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  return true;
}

bool SimpleDataframe::write_frame(uint8_t id, const uint8_t * data, size_t length)
{
  if (fd_ < 0 || id >= ID_MESSAGE_MAX || length > 255 || (length > 0 && data == nullptr)) {
    return false;
  }
  std::vector<uint8_t> packet;
  packet.reserve(length + 4);
  packet.push_back(0x5A);
  packet.push_back(id);
  packet.push_back(static_cast<uint8_t>(length));
  uint8_t checksum = static_cast<uint8_t>(0x5A + id + length);
  for (size_t index = 0; index < length; ++index) {
    packet.push_back(data[index]);
    checksum = static_cast<uint8_t>(checksum + data[index]);
  }
  packet.push_back(checksum);
  size_t written = 0;
  while (written < packet.size()) {
    const auto result = ::write(fd_, packet.data() + written, packet.size() - written);
    if (result < 0 && errno == EINTR) {
      continue;
    }
    if (result <= 0) {
      return false;
    }
    written += static_cast<size_t>(result);
  }
  return true;
}

bool SimpleDataframe::transact(
  uint8_t id, const uint8_t * data, size_t length, Frame & response, int timeout_ms)
{
  return write_frame(id, data, length) && read_frame(response, timeout_ms);
}

bool SimpleDataframe::read_frame(Frame & response, int timeout_ms)
{
  if (fd_ < 0) {
    return false;
  }
  enum class State { Head, Id, Length, Data, Check };
  State state = State::Head;
  uint8_t checksum = 0;
  size_t expected = 0;
  std::vector<uint8_t> payload;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  std::array<uint8_t, 512> buffer{};
  while (std::chrono::steady_clock::now() < deadline) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now()).count();
    pollfd descriptor{fd_, POLLIN, 0};
    const int ready = ::poll(&descriptor, 1, static_cast<int>(remaining));
    if (ready < 0 && errno == EINTR) {
      continue;
    }
    if (ready <= 0) {
      return false;
    }
    const auto count = ::read(fd_, buffer.data(), buffer.size());
    if (count < 0 && (errno == EINTR || errno == EAGAIN)) {
      continue;
    }
    if (count <= 0) {
      return false;
    }
    for (ssize_t index = 0; index < count; ++index) {
      const uint8_t byte = buffer[static_cast<size_t>(index)];
      switch (state) {
        case State::Head:
          if (byte == 0x5A) {
            checksum = byte;
            payload.clear();
            state = State::Id;
          }
          break;
        case State::Id:
          if (byte < ID_MESSAGE_MAX) {
            response.id = byte;
            checksum = static_cast<uint8_t>(checksum + byte);
            state = State::Length;
          } else {
            state = State::Head;
          }
          break;
        case State::Length:
          expected = byte;
          checksum = static_cast<uint8_t>(checksum + byte);
          state = expected == 0 ? State::Check : State::Data;
          break;
        case State::Data:
          payload.push_back(byte);
          checksum = static_cast<uint8_t>(checksum + byte);
          if (payload.size() >= expected) {
            state = State::Check;
          }
          break;
        case State::Check:
          state = State::Head;
          if (checksum == byte) {
            response.payload = std::move(payload);
            return true;
          }
          break;
      }
    }
  }
  return false;
}

}  // namespace abot_driver_ros2

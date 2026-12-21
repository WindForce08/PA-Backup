#include "bringup/serial_port.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>

namespace bringup
{

namespace
{
speed_t to_speed(int baud)
{
  switch (baud) {
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    case 1000000: return B1000000;
    default: return B115200;
  }
}
}  // namespace

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open(const std::string & device, int baud)
{
  close();
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    return false;
  }

  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    close();
    return false;
  }
  cfmakeraw(&tty);
  cfsetispeed(&tty, to_speed(baud));
  cfsetospeed(&tty, to_speed(baud));
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CRTSCTS;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    close();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  rx_buffer_.clear();
  return true;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SerialPort::write_line(const std::string & line)
{
  if (fd_ < 0) {
    return false;
  }
  const std::string data = line + "\n";
  size_t sent = 0;
  while (sent < data.size()) {
    const ssize_t n = ::write(fd_, data.data() + sent, data.size() - sent);
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) {
        continue;
      }
      return false;
    }
    sent += static_cast<size_t>(n);
  }
  return true;
}

std::vector<std::string> SerialPort::read_lines()
{
  std::vector<std::string> lines;
  if (fd_ < 0) {
    return lines;
  }

  char buf[512];
  while (true) {
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n <= 0) {
      break;
    }
    rx_buffer_.append(buf, static_cast<size_t>(n));
  }

  size_t start = 0;
  size_t pos;
  while ((pos = rx_buffer_.find('\n', start)) != std::string::npos) {
    std::string line = rx_buffer_.substr(start, pos - start);
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (!line.empty()) {
      lines.push_back(line);
    }
    start = pos + 1;
  }
  rx_buffer_.erase(0, start);
  if (rx_buffer_.size() > 4096) {
    rx_buffer_.clear();  // garbage without newlines
  }
  return lines;
}

}  // namespace bringup

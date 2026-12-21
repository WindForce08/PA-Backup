#ifndef BRINGUP__SERIAL_PORT_HPP_
#define BRINGUP__SERIAL_PORT_HPP_

#include <string>
#include <vector>

namespace bringup
{

// Minimal non-blocking line-based serial port (POSIX termios).
class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();

  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  bool open(const std::string & device, int baud);
  void close();
  bool is_open() const {return fd_ >= 0;}

  // Write one line ("\n" is appended). Returns false on error.
  bool write_line(const std::string & line);

  // Return every complete line received since the last call (without "\n").
  std::vector<std::string> read_lines();

private:
  int fd_ = -1;
  std::string rx_buffer_;
};

}  // namespace bringup

#endif  // BRINGUP__SERIAL_PORT_HPP_

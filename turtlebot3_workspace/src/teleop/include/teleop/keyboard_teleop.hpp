#ifndef TELEOP__KEYBOARD_TELEOP_HPP_
#define TELEOP__KEYBOARD_TELEOP_HPP_

#include <termios.h>

#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

namespace teleop
{

// Puts the terminal into "one key at a time, no echo" mode and restores it.
class RawTerminal
{
public:
  RawTerminal();
  ~RawTerminal();

  // Wait up to timeout_ms for a key. Returns the key or -1 when none.
  int read_key(int timeout_ms);

private:
  termios saved_{};
  bool ok_ = false;
};

// Keyboard teleop: keys change the target velocity, which is published
// continuously on /cmd_vel at publish_rate.
class KeyboardTeleop : public rclcpp::Node
{
public:
  KeyboardTeleop();

  // Apply one key. Returns false when the user asked to quit.
  bool handle_key(int key);
  void publish();
  void publish_stop();
  void print_status() const;
  double publish_period() const {return 1.0 / publish_rate_;}

private:
  bool stamped_;
  std::string frame_id_;
  double linear_step_;
  double angular_step_;
  double max_linear_vel_;
  double max_angular_vel_;
  double publish_rate_;

  double linear_ = 0.0;
  double angular_ = 0.0;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;
};

}  // namespace teleop

#endif  // TELEOP__KEYBOARD_TELEOP_HPP_

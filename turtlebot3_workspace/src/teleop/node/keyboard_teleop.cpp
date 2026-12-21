#include "teleop/keyboard_teleop.hpp"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>

namespace teleop
{

static const char * kHelp =
  "\n"
  "Keyboard teleop\n"
  "---------------------------\n"
  "        w\n"
  "   a    s    d\n"
  "        x\n"
  "\n"
  "w / x : linear  + / -\n"
  "a / d : angular + / - (left / right)\n"
  "s, space : stop\n"
  "q, Ctrl-C : quit (sends stop)\n"
  "---------------------------\n";

// ---------------------------------------------------------------------------
// RawTerminal
// ---------------------------------------------------------------------------
RawTerminal::RawTerminal()
{
  if (!isatty(STDIN_FILENO) || tcgetattr(STDIN_FILENO, &saved_) != 0) {
    return;
  }
  termios raw = saved_;
  raw.c_lflag &= ~(ICANON | ECHO);   // keep ISIG so Ctrl-C still works
  raw.c_cc[VMIN] = 0;
  raw.c_cc[VTIME] = 0;
  ok_ = tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0;
}

RawTerminal::~RawTerminal()
{
  if (ok_) {
    tcsetattr(STDIN_FILENO, TCSANOW, &saved_);
  }
}

int RawTerminal::read_key(int timeout_ms)
{
  pollfd pfd{STDIN_FILENO, POLLIN, 0};
  if (poll(&pfd, 1, timeout_ms) <= 0) {
    return -1;
  }
  char c;
  if (read(STDIN_FILENO, &c, 1) != 1) {
    return -1;
  }
  return static_cast<unsigned char>(c);
}

// ---------------------------------------------------------------------------
// KeyboardTeleop
// ---------------------------------------------------------------------------
KeyboardTeleop::KeyboardTeleop()
: Node("keyboard_teleop")
{
  stamped_ = declare_parameter("stamped", true);
  frame_id_ = declare_parameter("frame_id", std::string("base_footprint"));
  linear_step_ = declare_parameter("linear_step", 0.01);
  angular_step_ = declare_parameter("angular_step", 0.1);
  max_linear_vel_ = declare_parameter("max_linear_vel", 0.26);
  max_angular_vel_ = declare_parameter("max_angular_vel", 1.82);
  publish_rate_ = declare_parameter("publish_rate", 10.0);

  if (stamped_) {
    stamped_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
  } else {
    twist_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  }
}

bool KeyboardTeleop::handle_key(int key)
{
  switch (key) {
    case 'w': linear_ += linear_step_; break;
    case 'x': linear_ -= linear_step_; break;
    case 'a': angular_ += angular_step_; break;
    case 'd': angular_ -= angular_step_; break;
    case 's':
    case ' ':
      linear_ = 0.0;
      angular_ = 0.0;
      break;
    case 'q':
      return false;
    default:
      return true;
  }
  linear_ = std::clamp(linear_, -max_linear_vel_, max_linear_vel_);
  angular_ = std::clamp(angular_, -max_angular_vel_, max_angular_vel_);
  print_status();
  return true;
}

void KeyboardTeleop::publish()
{
  if (stamped_) {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = frame_id_;
    msg.twist.linear.x = linear_;
    msg.twist.angular.z = angular_;
    stamped_pub_->publish(msg);
  } else {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = linear_;
    msg.angular.z = angular_;
    twist_pub_->publish(msg);
  }
}

void KeyboardTeleop::publish_stop()
{
  linear_ = 0.0;
  angular_ = 0.0;
  for (int i = 0; i < 3; ++i) {
    publish();
  }
}

void KeyboardTeleop::print_status() const
{
  std::printf("\rlinear %+.2f m/s   angular %+.2f rad/s   ", linear_, angular_);
  std::fflush(stdout);
}

}  // namespace teleop

namespace
{
std::atomic<bool> g_quit{false};
void on_signal(int) {g_quit = true;}
}  // namespace

int main(int argc, char ** argv)
{
  // Handle Ctrl-C ourselves so a stop command can still be published.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  auto node = std::make_shared<teleop::KeyboardTeleop>();

  std::puts(teleop::kHelp);
  if (!isatty(STDIN_FILENO)) {
    RCLCPP_ERROR(node->get_logger(), "needs a terminal: run with `ros2 run teleop keyboard_teleop`");
    rclcpp::shutdown();
    return 1;
  }

  {
    teleop::RawTerminal terminal;
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    node->print_status();

    const auto period = std::chrono::duration<double>(node->publish_period());
    auto next_pub = std::chrono::steady_clock::now();

    while (!g_quit && rclcpp::ok()) {
      const int key = terminal.read_key(20);
      if (key >= 0 && !node->handle_key(key)) {
        break;
      }
      const auto t = std::chrono::steady_clock::now();
      if (t >= next_pub) {
        node->publish();
        next_pub = t + std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
      }
      executor.spin_some();
    }

    node->publish_stop();
  }  // terminal restored here

  std::puts("\nbye");
  rclcpp::shutdown();
  return 0;
}

#include "bringup/base_driver_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.hpp"

namespace bringup
{

BaseDriverNode::BaseDriverNode(const rclcpp::NodeOptions & options)
: Node("base_driver", options)
{
  hardware_ = declare_parameter("hardware", std::string("fake"));
  port_ = declare_parameter("port", std::string("/dev/ttyACM0"));
  baud_ = declare_parameter("baud", 115200);
  wheel_radius_ = declare_parameter("wheel_radius", 0.033);
  wheel_separation_ = declare_parameter("wheel_separation", 0.288);
  max_linear_vel_ = declare_parameter("max_linear_vel", 0.26);
  max_angular_vel_ = declare_parameter("max_angular_vel", 1.82);
  cmd_timeout_ = declare_parameter("cmd_timeout", 0.5);
  publish_rate_ = declare_parameter("publish_rate", 30.0);
  publish_tf_ = declare_parameter("publish_tf", true);
  odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
  base_frame_ = declare_parameter("base_frame", std::string("base_footprint"));
  imu_frame_ = declare_parameter("imu_frame", std::string("imu_link"));
  left_wheel_joint_ = declare_parameter("left_wheel_joint", std::string("wheel_left_joint"));
  right_wheel_joint_ = declare_parameter("right_wheel_joint", std::string("wheel_right_joint"));
  left_wheel_sign_ = declare_parameter("left_wheel_reversed", false) ? -1.0 : 1.0;
  right_wheel_sign_ = declare_parameter("right_wheel_reversed", false) ? -1.0 : 1.0;
  const bool use_stamped = declare_parameter("use_stamped_cmd_vel", true);
  sound_ = declare_parameter("sound", true);

  if (hardware_ != "fake" && hardware_ != "opencr") {
    RCLCPP_WARN(get_logger(), "unknown hardware '%s', using fake", hardware_.c_str());
    hardware_ = "fake";
  }

  if (use_stamped) {
    cmd_stamped_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel", 10,
      [this](const geometry_msgs::msg::TwistStamped & msg) {
        on_cmd_vel(msg.twist.linear.x, msg.twist.angular.z);
      });
  } else {
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist & msg) {
        on_cmd_vel(msg.linear.x, msg.angular.z);
      });
  }

  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
  joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
  if (hardware_ == "opencr") {
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu", 10);
    battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>("battery_state", 10);
  }
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  last_cmd_time_ = now();
  last_update_ = now();
  last_hw_state_time_ = now();

  open_hardware();

  const auto period = std::chrono::duration<double>(1.0 / publish_rate_);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() {on_timer();});

  RCLCPP_INFO(
    get_logger(), "base_driver ready (hardware=%s, wheel_radius=%.3f, wheel_separation=%.3f, "
    "cmd_vel %s)", hardware_.c_str(), wheel_radius_, wheel_separation_,
    use_stamped ? "TwistStamped" : "Twist");
}

BaseDriverNode::~BaseDriverNode()
{
  if (serial_.is_open()) {
    serial_.write_line("V 0 0");
    if (sound_) {
      serial_.write_line("K 2");   // falling chirp: bringup is shutting down
    }
    serial_.write_line("T 0");
  }
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
void BaseDriverNode::on_cmd_vel(double linear, double angular)
{
  const double v = std::clamp(linear, -max_linear_vel_, max_linear_vel_);
  const double w = std::clamp(angular, -max_angular_vel_, max_angular_vel_);

  // Body velocity -> wheel angular velocity (rad/s)
  cmd_left_ = (v - w * wheel_separation_ / 2.0) / wheel_radius_;
  cmd_right_ = (v + w * wheel_separation_ / 2.0) / wheel_radius_;
  last_cmd_time_ = now();
}

void BaseDriverNode::on_timer()
{
  const rclcpp::Time stamp = now();
  const double dt = (stamp - last_update_).seconds();
  last_update_ = stamp;
  if (dt <= 0.0) {
    return;
  }

  // Stop the robot if commands stop arriving.
  if ((stamp - last_cmd_time_).seconds() > cmd_timeout_) {
    cmd_left_ = 0.0;
    cmd_right_ = 0.0;
  }

  write_hardware(cmd_left_, cmd_right_);

  WheelState wheels;
  if (!read_hardware(dt, wheels)) {
    return;   // no data from the hardware yet
  }

  update_odometry(wheels);
  publish_odometry(stamp, v_, w_);
  publish_joint_states(stamp, wheels);
  if (imu_pub_) {
    publish_imu(stamp);
  }
}

// ---------------------------------------------------------------------------
// Hardware
// ---------------------------------------------------------------------------
bool BaseDriverNode::open_hardware()
{
  if (hardware_ != "opencr") {
    return true;
  }
  if (!serial_.open(port_, baud_)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "cannot open %s (retrying)", port_.c_str());
    return false;
  }
  RCLCPP_INFO(get_logger(), "opened %s", port_.c_str());
  serial_.write_line("?");   // firmware answers "I status motors=... torque=..."
  serial_.write_line("T 1");
  if (sound_) {
    serial_.write_line("K 1");   // rising chirp: bringup is connected
  }
  return true;
}

void BaseDriverNode::write_hardware(double left_wheel_vel, double right_wheel_vel)
{
  if (hardware_ != "opencr") {
    return;
  }
  if (!serial_.is_open() && !open_hardware()) {
    return;
  }
  char line[64];
  std::snprintf(
    line, sizeof(line), "V %.4f %.4f",
    left_wheel_sign_ * left_wheel_vel, right_wheel_sign_ * right_wheel_vel);
  if (!serial_.write_line(line)) {
    RCLCPP_ERROR(get_logger(), "serial write failed, reopening");
    serial_.close();
  }
}

bool BaseDriverNode::read_hardware(double dt, WheelState & wheels)
{
  if (hardware_ == "fake") {
    // The wheels follow the command exactly.
    fake_wheels_.left_vel = cmd_left_;
    fake_wheels_.right_vel = cmd_right_;
    fake_wheels_.left_pos += cmd_left_ * dt;
    fake_wheels_.right_pos += cmd_right_ * dt;
    wheels = fake_wheels_;
    return true;
  }

  for (const auto & line : serial_.read_lines()) {
    if (line.rfind("S ", 0) == 0) {
      if (parse_state_line(line)) {
        hw_state_received_ = true;
        last_hw_state_time_ = now();
      }
    } else if (line.rfind("B ", 0) == 0) {
      parse_battery_line(line);
    } else if (line.rfind("E ", 0) == 0) {
      RCLCPP_ERROR(get_logger(), "opencr: %s", line.c_str() + 2);
    } else if (line.rfind("I ", 0) == 0) {
      RCLCPP_INFO(get_logger(), "opencr: %s", line.c_str() + 2);
    }
  }

  if (!hw_state_received_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for opencr state");
    return false;
  }
  if ((now() - last_hw_state_time_).seconds() > 1.0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "opencr state is stale");
  }
  wheels = hw_wheels_;
  return true;
}

bool BaseDriverNode::parse_state_line(const std::string & line)
{
  // S <ms> <lpos> <rpos> <lvel> <rvel> <qw> <qx> <qy> <qz> <gx> <gy> <gz> <ax> <ay> <az>
  std::istringstream in(line.substr(2));
  double ms;
  WheelState s;
  double q[4];
  double g[3];
  double a[3];
  if (!(in >> ms >> s.left_pos >> s.right_pos >> s.left_vel >> s.right_vel >>
    q[0] >> q[1] >> q[2] >> q[3] >> g[0] >> g[1] >> g[2] >> a[0] >> a[1] >> a[2]))
  {
    return false;
  }
  s.left_pos *= left_wheel_sign_;
  s.left_vel *= left_wheel_sign_;
  s.right_pos *= right_wheel_sign_;
  s.right_vel *= right_wheel_sign_;
  hw_wheels_ = s;
  std::copy(q, q + 4, imu_quat_);
  std::copy(g, g + 3, imu_gyro_);
  std::copy(a, a + 3, imu_accel_);
  return true;
}

bool BaseDriverNode::parse_battery_line(const std::string & line)
{
  // B <volts> <none|ok|low|critical>
  // The firmware averages the voltage over about 3 s and decides the level itself
  // (thresholds in firmware/opencr_base), so this node only reports it.
  std::istringstream in(line.substr(2));
  double volts;
  std::string level;
  if (!(in >> volts >> level)) {
    return false;
  }

  if (level != battery_level_) {
    if (level == "critical") {
      RCLCPP_ERROR(get_logger(), "battery critical %.2f V: stop and charge now", volts);
    } else if (level == "low") {
      RCLCPP_WARN(get_logger(), "battery low %.2f V: charge soon", volts);
    } else if (level == "none") {
      RCLCPP_WARN(get_logger(), "no battery voltage (%.2f V): OpenCR is on USB power only", volts);
    } else {
      RCLCPP_INFO(get_logger(), "battery %s %.2f V", level.c_str(), volts);
    }
    battery_level_ = level;
  }

  // Only the voltage is measured. The rest stays NaN / unknown as the message asks.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  sensor_msgs::msg::BatteryState msg;
  msg.header.stamp = now();
  msg.header.frame_id = base_frame_;
  msg.voltage = volts;
  msg.temperature = nan;
  msg.current = nan;
  msg.charge = nan;
  msg.capacity = nan;
  msg.design_capacity = nan;
  msg.percentage = nan;
  msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
  msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
  msg.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LIPO;
  msg.present = level != "none";
  battery_pub_->publish(msg);
  return true;
}

// ---------------------------------------------------------------------------
// Odometry
// ---------------------------------------------------------------------------
void BaseDriverNode::update_odometry(const WheelState & wheels)
{
  if (!odom_initialized_) {
    prev_left_pos_ = wheels.left_pos;
    prev_right_pos_ = wheels.right_pos;
    odom_initialized_ = true;
    return;
  }

  // Wheel travel since last update -> body motion
  const double dl = (wheels.left_pos - prev_left_pos_) * wheel_radius_;
  const double dr = (wheels.right_pos - prev_right_pos_) * wheel_radius_;
  prev_left_pos_ = wheels.left_pos;
  prev_right_pos_ = wheels.right_pos;

  const double ds = (dr + dl) / 2.0;
  const double dyaw = (dr - dl) / wheel_separation_;

  // Midpoint integration
  const double mid_yaw = yaw_ + dyaw / 2.0;
  x_ += ds * std::cos(mid_yaw);
  y_ += ds * std::sin(mid_yaw);
  yaw_ = std::atan2(std::sin(yaw_ + dyaw), std::cos(yaw_ + dyaw));

  // Body velocity from the measured wheel velocity
  v_ = wheel_radius_ * (wheels.right_vel + wheels.left_vel) / 2.0;
  w_ = wheel_radius_ * (wheels.right_vel - wheels.left_vel) / wheel_separation_;
}

void BaseDriverNode::publish_odometry(const rclcpp::Time & stamp, double v, double w)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw_);

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = stamp;
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_frame_;
  odom.pose.pose.position.x = x_;
  odom.pose.pose.position.y = y_;
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();
  odom.pose.pose.orientation.w = q.w();
  odom.twist.twist.linear.x = v;
  odom.twist.twist.angular.z = w;
  odom_pub_->publish(odom);

  if (publish_tf_) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }
}

void BaseDriverNode::publish_joint_states(const rclcpp::Time & stamp, const WheelState & wheels)
{
  sensor_msgs::msg::JointState js;
  js.header.stamp = stamp;
  js.name = {left_wheel_joint_, right_wheel_joint_};
  js.position = {wheels.left_pos, wheels.right_pos};
  js.velocity = {wheels.left_vel, wheels.right_vel};
  joint_pub_->publish(js);
}

void BaseDriverNode::publish_imu(const rclcpp::Time & stamp)
{
  sensor_msgs::msg::Imu imu;
  imu.header.stamp = stamp;
  imu.header.frame_id = imu_frame_;
  imu.orientation.w = imu_quat_[0];
  imu.orientation.x = imu_quat_[1];
  imu.orientation.y = imu_quat_[2];
  imu.orientation.z = imu_quat_[3];
  imu.angular_velocity.x = imu_gyro_[0];
  imu.angular_velocity.y = imu_gyro_[1];
  imu.angular_velocity.z = imu_gyro_[2];
  imu.linear_acceleration.x = imu_accel_[0];
  imu.linear_acceleration.y = imu_accel_[1];
  imu.linear_acceleration.z = imu_accel_[2];
  imu_pub_->publish(imu);
}

}  // namespace bringup

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<bringup::BaseDriverNode>());
  rclcpp::shutdown();
  return 0;
}

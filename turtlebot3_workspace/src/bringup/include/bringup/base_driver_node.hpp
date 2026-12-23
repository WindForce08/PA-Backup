#ifndef BRINGUP__BASE_DRIVER_NODE_HPP_
#define BRINGUP__BASE_DRIVER_NODE_HPP_

#include <memory>
#include <string>

#include "bringup/serial_port.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

namespace bringup
{

// Differential-drive base driver.
//
// Receives velocity commands on /cmd_vel, limits them, sends wheel commands
// to the hardware and integrates wheel odometry from the wheel positions.
//
// hardware parameter:
//   fake   - no hardware: wheels follow the command exactly (PC only)
//   opencr - firmware/opencr_base on OpenCR over USB serial
//
// With opencr it also publishes /battery_state from the firmware's "B <volts> <level>"
// line (1 Hz) and logs when the level changes (ok / low / critical / none).
// With sound: true the OpenCR buzzer chirps up when the driver connects and
// down when it shuts down ("K 1" / "K 2").
class BaseDriverNode : public rclcpp::Node
{
public:
  explicit BaseDriverNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~BaseDriverNode() override;

private:
  struct WheelState
  {
    double left_pos = 0.0;   // rad
    double right_pos = 0.0;  // rad
    double left_vel = 0.0;   // rad/s
    double right_vel = 0.0;  // rad/s
  };

  void on_cmd_vel(double linear, double angular);
  void on_timer();

  // Hardware access
  bool open_hardware();
  void write_hardware(double left_wheel_vel, double right_wheel_vel);
  bool read_hardware(double dt, WheelState & wheels);
  bool parse_state_line(const std::string & line);
  bool parse_battery_line(const std::string & line);

  void update_odometry(const WheelState & wheels);
  void publish_odometry(const rclcpp::Time & stamp, double v, double w);
  void publish_joint_states(const rclcpp::Time & stamp, const WheelState & wheels);
  void publish_imu(const rclcpp::Time & stamp);

  // Parameters
  std::string hardware_;
  std::string port_;
  int baud_;
  double wheel_radius_;
  double wheel_separation_;
  double max_linear_vel_;
  double max_angular_vel_;
  double cmd_timeout_;
  double publish_rate_;
  bool publish_tf_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string imu_frame_;
  std::string left_wheel_joint_;
  std::string right_wheel_joint_;
  double left_wheel_sign_;    // +1 or -1: flips the wheel's command and reading
  double right_wheel_sign_;
  bool sound_;                // connect / shutdown chirps on the OpenCR buzzer

  // Command state
  double cmd_left_ = 0.0;   // rad/s
  double cmd_right_ = 0.0;  // rad/s
  rclcpp::Time last_cmd_time_;

  // Hardware state
  SerialPort serial_;
  WheelState fake_wheels_;
  WheelState hw_wheels_;
  double imu_quat_[4] = {1.0, 0.0, 0.0, 0.0};   // w x y z
  double imu_gyro_[3] = {0.0, 0.0, 0.0};        // rad/s
  double imu_accel_[3] = {0.0, 0.0, 0.0};       // m/s^2
  bool hw_state_received_ = false;
  std::string battery_level_;   // last level from the firmware ("" until the first B line)
  rclcpp::Time last_hw_state_time_;

  // Odometry state
  bool odom_initialized_ = false;
  double prev_left_pos_ = 0.0;
  double prev_right_pos_ = 0.0;
  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;
  double v_ = 0.0;
  double w_ = 0.0;
  rclcpp::Time last_update_;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_stamped_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace bringup

#endif  // BRINGUP__BASE_DRIVER_NODE_HPP_

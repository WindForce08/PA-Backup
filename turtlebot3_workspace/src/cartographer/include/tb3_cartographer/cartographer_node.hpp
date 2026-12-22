#ifndef TB3_CARTOGRAPHER__CARTOGRAPHER_NODE_HPP_
#define TB3_CARTOGRAPHER__CARTOGRAPHER_NODE_HPP_

#include <memory>
#include <string>

#include "cartographer_ros/node.h"
#include "cartographer_ros/node_options.h"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace tb3_cartographer
{

// Settings from the command line (see node/cartographer_node.cpp for flags).
struct RunOptions
{
  std::string configuration_directory;  // folder with the .lua file
  std::string configuration_basename;   // .lua file name
  std::string load_state_filename;      // .pbstream to start from ("" = none)
  bool load_frozen_state = true;        // loaded trajectories stay fixed
  std::string save_state_filename;      // .pbstream to write in Finish() ("" = none)
  bool start_trajectory_with_default_topics = true;  // scan, odom, imu
  bool collect_metrics = false;
};

// Cartographer 2D/3D SLAM on top of libcartographer_ros.so.
//
// Replaces the installed cartographer_ros cartographer_node, which dies at
// start-up on duplicate gflags (the library and the executable both define
// collect_metrics, configuration_directory, ...).
//
// Inputs : scan / odom / imu topics as set in the .lua, TF (odom->base, urdf)
// Outputs: map->odom TF, /submap_list, /trajectory_node_list, services
class CartographerNode
{
public:
  CartographerNode(rclcpp::Node::SharedPtr ros_node, const RunOptions & options);

  CartographerNode(const CartographerNode &) = delete;
  CartographerNode & operator=(const CartographerNode &) = delete;

  // Finish all trajectories, run the final optimization and save the state
  // (if save_state_filename is set). Call once, after spinning stops.
  void Finish();

private:
  rclcpp::Node::SharedPtr ros_node_;
  RunOptions options_;

  cartographer_ros::NodeOptions node_options_;
  cartographer_ros::TrajectoryOptions trajectory_options_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;  // spins its own thread
  std::unique_ptr<cartographer_ros::Node> slam_;
};

}  // namespace tb3_cartographer

#endif  // TB3_CARTOGRAPHER__CARTOGRAPHER_NODE_HPP_

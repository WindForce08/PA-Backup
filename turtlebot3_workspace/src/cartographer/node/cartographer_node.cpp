// tb3_cartographer: our own Cartographer SLAM node.
//
// Why this exists: the installed /opt/ros/lyrical cartographer_node dies at
// start-up with
//   ERROR: flag 'collect_metrics' was defined more than once
//          (in files './src/offline_node.cpp' and './src/node_main.cpp')
// because libcartographer_ros.so already defines these gflags (from
// offline_node.cpp) and the installed executable defines them again:
//   collect_metrics, configuration_directory, load_state_filename,
//   load_frozen_state, save_state_filename
// gflags aborts on the second definition, before main() runs.
//
// This node uses the SLAM code in libcartographer_ros.so as is. It only
// DECLAREs the flags the library already owns and DEFINEs the ones the
// library does not have, so every flag is registered once.
//
// Command line (same style as the installed node):
//   -configuration_directory DIR   folder with the .lua file
//   -configuration_basename FILE   .lua file name
//   -load_state_filename FILE      start from a saved .pbstream (optional)
//   -load_frozen_state             loaded trajectories stay fixed (default true)
//   -save_state_filename FILE      write a .pbstream when the node stops
//   -start_trajectory_with_default_topics   (default true)
//   -collect_metrics               (default false)

#include "tb3_cartographer/cartographer_node.hpp"

#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "cartographer/mapping/map_builder.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

// Owned by libcartographer_ros.so: declare only (defining them again is the bug).
DECLARE_string(configuration_directory);
DECLARE_bool(collect_metrics);
DECLARE_string(load_state_filename);
DECLARE_bool(load_frozen_state);
DECLARE_string(save_state_filename);

// Not in the library: ours.
DEFINE_string(configuration_basename, "",
              "Cartographer .lua file name inside -configuration_directory.");
DEFINE_bool(start_trajectory_with_default_topics, true,
            "Start the first trajectory on the default topics (scan, odom, imu).");

namespace tb3_cartographer
{

CartographerNode::CartographerNode(rclcpp::Node::SharedPtr ros_node, const RunOptions & options)
: ros_node_(std::move(ros_node)), options_(options)
{
  std::tie(node_options_, trajectory_options_) =
    cartographer_ros::LoadOptions(options_.configuration_directory, options_.configuration_basename);

  // TF: the listener spins its own thread, so lookups with a timeout work.
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(ros_node_->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  slam_ = std::make_unique<cartographer_ros::Node>(
    node_options_,
    cartographer::mapping::CreateMapBuilder(node_options_.map_builder_options),
    tf_buffer_, ros_node_, options_.collect_metrics);

  if (!options_.load_state_filename.empty()) {
    RCLCPP_INFO(ros_node_->get_logger(), "Loading state: %s",
      options_.load_state_filename.c_str());
    slam_->LoadState(options_.load_state_filename, options_.load_frozen_state);
  }

  if (options_.start_trajectory_with_default_topics) {
    slam_->StartTrajectoryWithDefaultTopics(trajectory_options_);
  }

  RCLCPP_INFO(ros_node_->get_logger(), "Cartographer running (%s/%s)",
    options_.configuration_directory.c_str(), options_.configuration_basename.c_str());
}

void CartographerNode::Finish()
{
  slam_->FinishAllTrajectories();
  slam_->RunFinalOptimization();

  if (!options_.save_state_filename.empty()) {
    RCLCPP_INFO(ros_node_->get_logger(), "Saving state: %s",
      options_.save_state_filename.c_str());
    slam_->SerializeState(options_.save_state_filename, true /* include_unfinished_submaps */);
  }
}

}  // namespace tb3_cartographer

int main(int argc, char ** argv)
{
  // Split ROS arguments (--ros-args ...) from ours, so gflags never sees them.
  std::vector<std::string> args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  std::vector<char *> flag_argv;
  for (auto & a : args) {
    flag_argv.push_back(a.data());
  }
  int flag_argc = static_cast<int>(flag_argv.size());
  char ** flag_argv_ptr = flag_argv.data();

  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  google::SetUsageMessage("tb3_cartographer SLAM node");
  google::ParseCommandLineFlags(&flag_argc, &flag_argv_ptr, true);

  if (FLAGS_configuration_directory.empty() || FLAGS_configuration_basename.empty()) {
    LOG(ERROR) << "-configuration_directory and -configuration_basename are required.";
    rclcpp::shutdown();
    return 1;
  }

  tb3_cartographer::RunOptions options;
  options.configuration_directory = FLAGS_configuration_directory;
  options.configuration_basename = FLAGS_configuration_basename;
  options.load_state_filename = FLAGS_load_state_filename;
  options.load_frozen_state = FLAGS_load_frozen_state;
  options.save_state_filename = FLAGS_save_state_filename;
  options.start_trajectory_with_default_topics = FLAGS_start_trajectory_with_default_topics;
  options.collect_metrics = FLAGS_collect_metrics;

  auto ros_node = rclcpp::Node::make_shared("cartographer_node");
  {
    tb3_cartographer::CartographerNode cartographer(ros_node, options);
    rclcpp::spin(ros_node);   // until Ctrl-C
    cartographer.Finish();    // close the map cleanly
  }

  rclcpp::shutdown();
  return 0;
}

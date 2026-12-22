cmake_minimum_required(VERSION 3.16)
project(tb3_cartographer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cartographer REQUIRED)       # SLAM core (+ glog, gflags, lua, ceres)
find_package(cartographer_ros REQUIRED)   # ROS bridge: libcartographer_ros.so
find_package(cartographer_ros_msgs REQUIRED)

# ---------------------------------------------------------------------------
# Nodes
# ---------------------------------------------------------------------------
# Replaces the installed cartographer_node (dies on duplicate gflags).
add_executable(cartographer_node node/cartographer_node.cpp)
# cartographer_ros exports old-style variables, not a CMake target.
target_include_directories(cartographer_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(cartographer_node SYSTEM PRIVATE
  ${cartographer_ros_INCLUDE_DIRS})
target_link_libraries(cartographer_node
  ${cartographer_ros_LIBRARIES}
  cartographer
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${cartographer_ros_msgs_TARGETS})

install(TARGETS cartographer_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

# ---------------------------------------------------------------------------
# Shared resources (launch, config)
# ---------------------------------------------------------------------------
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

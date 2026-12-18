cmake_minimum_required(VERSION 3.16)
project(handmade_slam)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/save_map.sh
  DESTINATION lib/${PROJECT_NAME})

ament_package()

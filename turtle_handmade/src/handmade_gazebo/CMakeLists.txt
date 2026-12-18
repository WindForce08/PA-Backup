cmake_minimum_required(VERSION 3.16)
project(handmade_gazebo)

find_package(ament_cmake REQUIRED)

# 컴파일할 코드는 없고, 폴더들을 install/share/handmade_gazebo/ 로 복사만 한다
install(DIRECTORY config launch models urdf worlds
  DESTINATION share/${PROJECT_NAME})

# 파이썬 스크립트는 실행 파일로 설치 → ros2 run handmade_gazebo teleop_key.py
install(PROGRAMS scripts/teleop_key.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()

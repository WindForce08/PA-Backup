
먼저 분해. 노드 단위 로 묶기. 기능 정하기.
dependancy 확인 -> package.xml

1. State Publisher <exec_depend>robot_state_publisher</exec_depend>
- descroiption: URDF

2. Lidat 
- COIN_04 river Package

3. Camera 
- Intel realsense package

4. OpenCr Driver(Serial Driver)


  <exec_depend>trajectory_msgs</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  -> 어떤 타입의 토픽을 쓸건지 정의 

  <buildtool_depend>ament_cmake</buildtool_depend>
  -> Cmake list
  -> 지정 가능. 

  따로 분리해서 빌드하는 이유
  ->

  
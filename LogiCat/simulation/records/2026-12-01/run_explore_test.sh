#!/usr/bin/env bash
# Mock robot + slam_navigation.launch.py + explore_lite (src/.../config/explore.yaml) on an isolated localhost
# domain. Synthetic scan: ring wall at 2.8 m with a 60 deg opening (10 m returns there, beyond Cartographer's
# max_range, so they are inserted as free rays up to missing_data_ray_length = 3 m and leave unknown space
# behind the opening).
SP=/tmp/claude-1000/-home-pa31-GIT-LogiCat/5af0b5d6-766d-464b-a92d-7cad492dab97/scratchpad
WS=/home/pa31/GIT/LogiCat
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/lyrical/setup.bash
source $SP/carto_build/install/setup.bash
ros2 daemon stop >/dev/null 2>&1

SCAN=$(python3 -c "
import math
n=400
r=['10.0' if i < n//6 else '2.8' for i in range(n)]
print('{header: {stamp: now, frame_id: base_scan}, angle_min: 0.0, angle_max: %f, angle_increment: %f, '
      'time_increment: 0.0, scan_time: 0.1, range_min: 0.05, range_max: 12.0, ranges: [%s]}'
      % (2*math.pi*(n-1)/n, 2*math.pi/n, ','.join(r)))")

setsid ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock > $SP/ex_robot.log 2>&1 &
P1=$!
sleep 10
setsid ros2 launch turtlebot3_manipulation_bringup slam_navigation.launch.py > $SP/ex_slamnav.log 2>&1 &
P2=$!
setsid ros2 topic pub -r 10 /scan sensor_msgs/msg/LaserScan "$SCAN" > /dev/null 2>&1 &
P3=$!
sleep 30
setsid ros2 run explore_lite explore --ros-args --params-file \
  $WS/src/turtlebot3_manipulation_bringup/config/explore.yaml > $SP/ex_explore.log 2>&1 &
P4=$!
sleep 25

echo "== explore params"; for p in costmap_topic min_frontier_size return_to_init; do printf '%s: ' $p; ros2 param get /explore_node $p 2>&1; done
echo "== explore/status"; timeout 5 ros2 topic echo --once --qos-durability transient_local /explore/status 2>&1 | head -2
echo "== frontier markers"; timeout 6 ros2 topic echo --once /explore/frontiers 2>&1 | grep -c "ns: frontiers"
echo "== cmd_vel from Nav2 (cmd_vel_nav)"; timeout 5 ros2 topic echo --once /cmd_vel_nav 2>&1 | grep -A3 "linear" | head -4

for p in $P4 $P3 $P2 $P1; do kill -INT -- -$p 2>/dev/null; done
sleep 12
for p in $P4 $P3 $P2 $P1; do kill -KILL -- -$p 2>/dev/null; done
ros2 daemon stop >/dev/null 2>&1
echo "== explore log"; grep -v "^\s*$" $SP/ex_explore.log | head -25 | cut -c1-200
echo "== bt_navigator / planner"; grep -E "bt_navigator|planner_server|controller_server" $SP/ex_slamnav.log | grep -i -E "goal|navigat|plan|path|abort|fail" | head -12 | cut -c1-220

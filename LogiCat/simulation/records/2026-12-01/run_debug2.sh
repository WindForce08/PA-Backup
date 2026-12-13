#!/usr/bin/env bash
# Usage: run_slamnav_test.sh <lethal_cost_threshold>
# Mock robot + slam_navigation.launch.py + a synthetic ring scan at 2.8 m, on an isolated localhost domain.
SP=/tmp/claude-1000/-home-pa31-GIT-LogiCat/5af0b5d6-766d-464b-a92d-7cad492dab97/scratchpad
TH=${1:-65}
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/lyrical/setup.bash
source $SP/carto_build/install/setup.bash
ros2 daemon stop >/dev/null 2>&1

SCAN=$(python3 -c "
import math
n=400
print('{header: {stamp: now, frame_id: base_scan}, angle_min: 0.0, angle_max: %f, angle_increment: %f, '
      'time_increment: 0.0, scan_time: 0.1, range_min: 0.05, range_max: 12.0, ranges: [%s]}'
      % (2*math.pi*(n-1)/n, 2*math.pi/n, ','.join(['2.8']*n)))")

setsid ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock > $SP/robot_$TH.log 2>&1 &
P1=$!
sleep 10
setsid ros2 launch turtlebot3_manipulation_bringup slam_navigation.launch.py lethal_cost_threshold:=$TH > $SP/slamnav_$TH.log 2>&1 &
P2=$!
setsid ros2 topic pub -r 10 /scan sensor_msgs/msg/LaserScan "$SCAN" > /dev/null 2>&1 &
P3=$!
sleep 45

echo "== DEBUG"; ros2 topic info -v /global_costmap/static_layer 2>&1 | grep -E "Topic type:|Endpoint type|Reliability|Durability|Node name"; ros2 topic info /global_costmap/static_layer_updates 2>&1 | grep "Type"; ros2 topic info /global_costmap/costmap_updates 2>&1 | grep "Type"; echo "-- hz static_layer"; timeout 8 ros2 topic hz /global_costmap/static_layer 2>&1 | grep -m2 "average rate"; echo "-- hz static_layer_updates"; timeout 6 ros2 topic hz /global_costmap/static_layer_updates 2>&1 | grep -m1 "average rate" || echo "no messages";
echo "== amcl/map_server running?"; ros2 node list 2>/dev/null | grep -E "amcl|map_server" || echo "none"
echo "== lifecycle states"
for n in controller_server planner_server bt_navigator global_costmap/global_costmap; do
  printf '%s: ' $n; ros2 lifecycle get /$n 2>&1 | head -1
done
echo "== static layer threshold"; ros2 param get /global_costmap/global_costmap lethal_cost_threshold 2>&1
echo "== TF map->odom"; timeout 5 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -m2 -E "Translation|Exception|Lookup"
echo "== maps"; python3 $SP/check_maps.py

for p in $P3 $P2 $P1; do kill -INT -- -$p 2>/dev/null; done
sleep 12
for p in $P3 $P2 $P1; do kill -KILL -- -$p 2>/dev/null; done
ros2 daemon stop >/dev/null 2>&1
echo "== errors in slam_navigation log"; grep -E "\[ERROR\]|\[FATAL\]|process has died|Traceback" $SP/slamnav_$TH.log | grep -v "Failed to find" | head -15

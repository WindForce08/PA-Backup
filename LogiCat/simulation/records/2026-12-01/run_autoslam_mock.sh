#!/usr/bin/env bash
# Mock robot + auto_slam.launch.py on domain 88 (Isaac view uses 87). Ring wall 2.8 m with a 60 deg opening.
SP=/tmp/claude-1000/-home-pa31-GIT-LogiCat/5af0b5d6-766d-464b-a92d-7cad492dab97/scratchpad
export ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/lyrical/setup.bash
source $SP/carto_build/install/setup.bash
SCAN=$(python3 -c "
import math
n=400
r=['10.0' if i < n//6 else '2.8' for i in range(n)]
print('{header: {stamp: now, frame_id: base_scan}, angle_min: 0.0, angle_max: %f, angle_increment: %f, '
      'time_increment: 0.0, scan_time: 0.1, range_min: 0.05, range_max: 12.0, ranges: [%s]}'
      % (2*math.pi*(n-1)/n, 2*math.pi/n, ','.join(r)))")
setsid ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock > $SP/as_robot.log 2>&1 &
P1=$!
sleep 10
setsid ros2 launch turtlebot3_manipulation_bringup auto_slam.launch.py > $SP/as_launch.log 2>&1 &
P2=$!
setsid ros2 topic pub -r 10 /scan sensor_msgs/msg/LaserScan "$SCAN" > /dev/null 2>&1 &
P3=$!
sleep 45
echo "== explore params"; for p in costmap_topic min_frontier_size use_sim_time; do printf '%s: ' $p; ros2 param get /explore_node $p 2>&1; done
echo "== lethal_cost_threshold"; ros2 param get /global_costmap/global_costmap lethal_cost_threshold 2>&1
echo "== explore/status"; timeout 5 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /explore/status 2>&1 | head -3
for p in $P3 $P2 $P1; do kill -INT -- -$p 2>/dev/null; done
sleep 12
for p in $P3 $P2 $P1; do kill -KILL -- -$p 2>/dev/null; done
echo "== explore log"; grep "explore" $SP/as_launch.log | grep -v -E "^\s*$" | head -14 | cut -c1-200
echo "== nav goals"; grep -E "bt_navigator" $SP/as_launch.log | grep -i -E "goal|navigat" | head -4 | cut -c1-200
echo "== process errors"; grep -E "process has died|Traceback" $SP/as_launch.log | head

#!/usr/bin/env bash
# Mock whole-mission check: robot.launch.py mode:=mock + mission.launch.py mock:=true + mission_mock_world.py
# Usage: run_mission_mock.sh SCENARIO

SC=${1:-normal}
S=/tmp/claude-1000/-home-pa31-GIT-LogiCat/3eee519c-aa27-48b6-b9ea-2c815a039012/scratchpad
cd /home/pa31/GIT/LogiCat
source src/tools/lyrical_env.bash >/dev/null 2>&1
source install/setup.bash
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock > $S/mm_bringup_$SC.log 2>&1 &
B=$!
sleep 8
ros2 launch logicat_mission mission.launch.py mock:=true > $S/mm_mission_$SC.log 2>&1 &
M=$!
sleep 3
timeout 400 python3 src/logicat_mission/test/mission_mock_world.py --scenario $SC 2>&1 | tee $S/mm_world_$SC.log | grep -v "^  HW\|follow_path "
RC=${PIPESTATUS[0]}
kill -INT $M $B 2>/dev/null
sleep 3
kill -9 $M $B 2>/dev/null
pkill -9 -f "mission_node|ros2_control_node|robot_state_publisher|spawner" 2>/dev/null
echo "exit $RC"

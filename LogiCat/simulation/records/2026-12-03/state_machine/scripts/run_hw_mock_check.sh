#!/usr/bin/env bash
# Run mock bringup + mission_node (mock) on an isolated localhost domain, run the check, shut everything down.
S=/tmp/claude-1000/-home-pa31-GIT-LogiCat/3eee519c-aa27-48b6-b9ea-2c815a039012/scratchpad
source /opt/ros/lyrical/setup.bash
source /home/pa31/GIT/LogiCat/install/local_setup.bash
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
setsid ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock > $S/mock_bringup.log 2>&1 < /dev/null &
P1=$!
until grep -q "Configured and activated.*gripper_controller\|activated gripper_controller\|gripper_controller.*active" $S/mock_bringup.log 2>/dev/null; do
  timeout 1 tail -f /dev/null; [ $SECONDS -gt 60 ] && break
done
setsid ros2 launch logicat_mission mission.launch.py mock:=true > $S/mission_node.log 2>&1 < /dev/null &
P2=$!
timeout 120 python3 /home/pa31/GIT/LogiCat/src/logicat_mission/test/hardware_mock_check.py
RC=$?
for p in $P2 $P1; do kill -INT -- -$p 2>/dev/null; done
for i in $(seq 1 20); do kill -0 $P1 2>/dev/null || kill -0 $P2 2>/dev/null || break; timeout 1 tail -f /dev/null; done
kill -KILL -- -$P1 -$P2 2>/dev/null
echo "---- mission_node log (state lines)"
grep -E "\->|refused|up:" $S/mission_node.log | sed 's/^\[mission_node-1\] //' | cut -c1-170
echo "---- leftovers: $(ps -eo args | grep -cE '[r]os2_control_node|[m]ission_node')"
exit $RC

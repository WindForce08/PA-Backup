#!/usr/bin/env bash
# Bring up the merged robot in mock mode on an isolated, localhost-only domain; list controllers; shut down.
S=/tmp/claude-1000/-home-pa31-GIT-LogiCat/3eee519c-aa27-48b6-b9ea-2c815a039012/scratchpad
source /opt/ros/lyrical/setup.bash
source "$S/ws/install/local_setup.bash"
export ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
LOG="$S/mock_launch.log"
setsid ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock > "$LOG" 2>&1 < /dev/null &
PGID=$!
ok=0
for i in $(seq 1 30); do
  out=$(timeout -s KILL 8 ros2 control list_controllers 2>/dev/null)
  n=$(echo "$out" | grep -c " active")
  if [ "$n" -ge 3 ]; then ok=1; break; fi
  timeout 1 tail -f /dev/null 2>/dev/null   # ~1 s pause
done
echo "---- controllers (attempt $i)"; echo "$out"
echo "---- /joint_states sample"
timeout -s KILL 8 ros2 topic echo --once /joint_states --field name 2>/dev/null
timeout -s KILL 8 ros2 topic echo --once /joint_states --field position 2>/dev/null
kill -INT -- -"$PGID" 2>/dev/null
for i in $(seq 1 20); do kill -0 "$PGID" 2>/dev/null || break; timeout 1 tail -f /dev/null 2>/dev/null; done
kill -KILL -- -"$PGID" 2>/dev/null
echo "---- launch log errors"; grep -iE "error|fatal|exception" "$LOG" | grep -v "Error.*ignore" | head -10
echo "---- leftover processes"; ps -eo pid,args | grep -E "[r]os2_control_node|[r]obot_state_publisher|[s]pawner" | head
echo "mock_ok=$ok"

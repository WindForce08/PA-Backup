#!/usr/bin/env bash
# LogiCat-only Isaac test: export URDF, run src/sim/scene.py headless, robot.launch.py mode:=isaac, drive/arm check.
SP=/tmp/claude-1000/-home-pa31-GIT-LogiCat/5af0b5d6-766d-464b-a92d-7cad492dab97/scratchpad
cd /home/pa31/GIT/LogiCat
source /opt/ros/lyrical/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p simulation
python3 src/tools/export_urdf.py simulation/waffle.urdf || exit 1
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" setsid /home/pa31/pa-course/.venv-isaacsim/bin/python \
  src/sim/scene.py simulation/waffle.urdf --output simulation --headless > $SP/isaac_logicat.log 2>&1 &
PS=$!
for i in $(seq 1 60); do grep -q "Isaac Lab robot asset" $SP/isaac_logicat.log && break; sleep 2; done
sleep 8
echo "== isaac topics"; ros2 topic list | grep -E "clock|isaac|scan"
setsid ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=isaac > $SP/isaac_robot.log 2>&1 &
PR=$!
sleep 15
echo "== controllers"; ros2 control list_controllers 2>&1
echo "== hardware"; ros2 control list_hardware_components 2>&1 | grep -E "^Hardware|plugin|state" | head -8
python3 $SP/check_drive_arm.py --sim --speed 0.1 --seconds 5
kill -INT -- -$PR; sleep 8; kill -KILL -- -$PR 2>/dev/null
kill -INT -- -$PS; sleep 10; kill -KILL -- -$PS 2>/dev/null
echo "== errors"; grep -E "Traceback|process has died|\[ERROR\]" $SP/isaac_robot.log | head -5; grep -c Traceback $SP/isaac_logicat.log

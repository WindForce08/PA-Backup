#!/usr/bin/env bash
# Headless Project 3 Auto SLAM with state logging. Args: tag [extra scene.py args...]
SP=/tmp/claude-1000/-home-pa31-GIT-LogiCat/5af0b5d6-766d-464b-a92d-7cad492dab97/scratchpad
TAG=$1; shift
cd /home/pa31/GIT/LogiCat; source install/setup.bash
export ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" /home/pa31/pa-course/.venv-isaacsim/bin/python src/sim/scene.py \
  simulation/waffle.urdf --output simulation --world src/sim/worlds/project3/usd/project3_layout.usda --start 0.55 0.55 0 \
  --no-cameras --headless "$@" > $SP/$TAG.isaac.log 2>&1 &
PS=$!
until ros2 topic list --no-daemon 2>/dev/null | grep -q "^/isaac/ground_truth/pose$"; do sleep 2; done
python3 $SP/state_logger.py $SP/$TAG.csv & PL=$!
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=isaac > $SP/$TAG.robot.log 2>&1 & PR=$!
sleep 12
ros2 launch turtlebot3_manipulation_bringup auto_slam.launch.py use_sim_time:=true > $SP/$TAG.slam.log 2>&1 & PA=$!
sleep 25
python3 $SP/explore_monitor.py $SP/$TAG.tf.json 600 60 > $SP/$TAG.monitor.log 2>&1
ros2 run nav2_map_server map_saver_cli -f $SP/$TAG.map --ros-args -p use_sim_time:=true > /dev/null 2>&1
kill -INT $PA; sleep 8; kill -INT $PR; sleep 5; kill $PL; kill -TERM $PS; sleep 10
for p in $PA $PR $PL $PS; do kill -0 $p 2>/dev/null && kill -KILL $p; done
pkill -KILL -f "[c]omponent_container --isolated" ; pkill -KILL -f "[r]os2_control_node --ros-args"
echo done

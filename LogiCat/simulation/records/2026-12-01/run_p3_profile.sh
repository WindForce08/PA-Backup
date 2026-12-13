#!/usr/bin/env bash
# Headless Isaac Project 3 Auto SLAM with launch-argument profile. Args: tag [auto_slam args...]
SP=/tmp/claude-1000/-home-pa31-GIT-LogiCat/5af0b5d6-766d-464b-a92d-7cad492dab97/scratchpad
TAG=$1; shift
cd /home/pa31/GIT/LogiCat; source install/setup.bash
export ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_STATIC_PEERS
cleanup() {
  for pat in "[a]uto_slam.launch.py" "[r]obot.launch.py mode:=isaac"; do pkill -INT -f "$pat"; done; sleep 8
  pkill -TERM -f "[s]rc/sim/scene.py"; pkill -f "[s]tate_logger.py|[e]xplore_monitor.py|[c]md_logger.py"; sleep 8
  for pat in "[s]rc/sim/scene.py" "[r]os2_control_node" "[r]obot_state_publisher --ros" "[c]omponent_container" \
             "[t]urtlebot3_manipulation_cartographer/lib" "[o]ccupancy_grid_node" "[e]xplore_lite/lib" "[c]ontroller_manager/spawner" \
             "[a]uto_slam.launch.py" "[r]obot.launch.py mode:=isaac"; do pkill -KILL -f "$pat"; done
}
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" setsid -f /home/pa31/pa-course/.venv-isaacsim/bin/python src/sim/scene.py \
  simulation/waffle.urdf --output simulation --world src/sim/worlds/project3/usd/project3_layout.usda --start 0.55 0.55 0 \
  --no-cameras --headless > $SP/$TAG.isaac.log 2>&1 < /dev/null
until ros2 topic list --no-daemon 2>/dev/null | grep -q "^/isaac/ground_truth/pose$"; do sleep 2; done
setsid -f python3 $SP/state_logger.py $SP/$TAG.csv > /dev/null 2>&1 < /dev/null
setsid -f python3 $SP/cmd_logger.py $SP/$TAG.cmd.csv > /dev/null 2>&1 < /dev/null
setsid -f ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=isaac > $SP/$TAG.robot.log 2>&1 < /dev/null
sleep 12
setsid -f ros2 launch turtlebot3_manipulation_bringup auto_slam.launch.py use_sim_time:=true "$@" > $SP/$TAG.slam.log 2>&1 < /dev/null
sleep 25
python3 $SP/explore_monitor.py $SP/$TAG.tf.json 900 120 > $SP/$TAG.monitor.log 2>&1
ros2 run nav2_map_server map_saver_cli -f $SP/$TAG.map --ros-args -p use_sim_time:=true > /dev/null 2>&1
cleanup
echo done

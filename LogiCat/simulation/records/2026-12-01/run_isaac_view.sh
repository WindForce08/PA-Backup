#!/usr/bin/env bash
# Isaac Sim 6.1 GUI with LogiCat's robot URDF in the waffle_mpx test room (waffle_mpx sim/scene.py, unchanged).
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd /home/pa31/waffle_mpx/src
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" \
  exec /home/pa31/pa-course/.venv-isaacsim/bin/python sim/scene.py /tmp/claude-1000/-home-pa31-GIT-LogiCat/5af0b5d6-766d-464b-a92d-7cad492dab97/scratchpad/isaac_view/logicat.urdf --output /tmp/claude-1000/-home-pa31-GIT-LogiCat/5af0b5d6-766d-464b-a92d-7cad492dab97/scratchpad/isaac_view

#!/usr/bin/env bash
# PC 비상 정지 (12-10판): /estop(std_msgs/Empty) 발행. 대시보드 빨간 버튼과 같다. 풀기는 /hw/reset.
#   PI_IP=<주소> bash ~/GIT/LogiCat/real_2026-12-10/estop.sh
# 12-09 s1/estop.sh 는 그날 Pi 주소가 박혀 있어서 새로 만듦. 구독자를 1 s 기다렸다가 보내고, 없어도 10번 보낸다.
source /home/pa31/GIT/LogiCat/real_2026-12-10/env.bash >/dev/null || exit 1
mkdir -p "$D10/logs"
echo "$(date '+%T') /estop 발행 (도메인 $ROS_DOMAIN_ID, Pi $PI_IP)" | tee -a "$D10/logs/estop.log"
if ! ros2 topic pub -t 3 -r 10 -w 1 --max-wait-time-secs 1 /estop std_msgs/msg/Empty --qos-reliability reliable >/dev/null 2>&1; then
  echo "구독자를 못 찾음: 그래도 10번 보낸다. 안 멈추면 Pi: bash ~/LogiCat/src/tools/dev/real_estop.sh → bringup tmux Ctrl+C" | tee -a "$D10/logs/estop.log"
  ros2 topic pub -t 10 -r 10 /estop std_msgs/msg/Empty --qos-reliability reliable >/dev/null 2>&1
fi
echo "보냄. watch.py·대시보드에서 HW FAULT(H07)인지 본다. 풀기: ros2 service call /hw/reset std_srvs/srv/Trigger" | tee -a "$D10/logs/estop.log"

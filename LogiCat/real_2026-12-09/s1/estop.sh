#!/usr/bin/env bash
# PC 비상 정지: /estop(std_msgs/Empty) 발행. 대시보드 빨간 버튼과 같다. 풀기는 /hw/reset.
# 사람 터미널에서도 쓴다:  bash ~/GIT/LogiCat/real_2026-12-09/s1/estop.sh
# 구독자(hardware_state_machine)를 1 s까지 기다렸다가 보내고, 구독자가 없어도 10번 보낸다
# (ros2 topic pub -w는 구독자가 없으면 하나도 안 보내고 끝나기 때문, 12-09 확인).
source /home/pa31/GIT/LogiCat/real_2026-12-09/s1/env.bash >/dev/null || exit 1
echo "$(date '+%T') /estop 발행 (도메인 $ROS_DOMAIN_ID)" | tee -a "$S1/logs/estop.log"
if ! ros2 topic pub -t 3 -r 10 -w 1 --max-wait-time-secs 1 /estop std_msgs/msg/Empty >/dev/null 2>&1; then
  echo "구독자를 못 찾음: 그래도 10번 보낸다. hardware_state_machine이 없으면 Pi real_estop.sh → bringup tmux Ctrl+C" | tee -a "$S1/logs/estop.log"
  ros2 topic pub -t 10 -r 10 /estop std_msgs/msg/Empty >/dev/null 2>&1
fi
echo "보냄. 대시보드·/hw/state가 FAULT(H07)인지 본다." | tee -a "$S1/logs/estop.log"

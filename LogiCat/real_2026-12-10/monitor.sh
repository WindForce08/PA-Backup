#!/usr/bin/env bash
# 12-10 저녁: 사용자용 모니터 창 하나 (탭 1 watch.py, 탭 2 Enter = 비상 정지). Claude가 띄운다. (PC에 tmux 없음)
#   bash ~/GIT/LogiCat/real_2026-12-10/monitor.sh
D=/home/pa31/GIT/LogiCat/real_2026-12-10
gnome-terminal --window --title="LogiCat 모니터" --geometry=170x50 \
  -- bash -c "PI_IP=$PI_IP source $D/env.bash && python3 $D/watch.py; exec bash"
sleep 1
gnome-terminal --tab --title="비상 정지" \
  -- bash -c "while true; do echo; echo '=== 비상 정지: 여기서 Enter (로봇이 이상하면 바로) ==='; read -r _; PI_IP=$PI_IP bash $D/estop.sh; done"

#!/usr/bin/env bash
# 체크리스트 4번: 하드웨어 상태기계 IDLE·RUN·FAULT — 2026-12-10.
# 먼저 (다른 창) ros2 launch logicat_mission real.launch.py hardware_only:=true 가 떠 있어야 한다.
#   PI_IP=<주소> source ~/GIT/LogiCat/real_2026-12-10/env.bash; bash ~/GIT/LogiCat/real_2026-12-10/hw_test.sh
# 순서: 상태 → /hw/start → (RUN 이면 5 s 지켜봄) → /estop → FAULT·주행 컨트롤러 꺼짐 확인 → /hw/reset → 상태·컨트롤러
set -u
D=$(cd "$(dirname "$0")" && pwd)
EV=$D/logs/hw_events_$(date +%H%M%S).log
ros2 topic echo /mission/events logicat_interfaces/msg/MissionEvent --qos-reliability reliable > "$EV" 2>&1 &
EVP=$!
trap 'kill $EVP 2>/dev/null' EXIT

state() {  # 한 줄 요약: 상태, 고장, 경고, 배터리
  timeout 6 ros2 topic echo --once /hw/state logicat_interfaces/msg/HwState \
    --qos-durability transient_local --qos-reliability reliable 2>/dev/null | python3 "$D/hw_state_line.py"
}
drive() {  # diff_drive_controller 상태
  timeout 10 ros2 control list_controllers 2>/dev/null | command grep -E "diff_drive|arm_controller|gripper" | sed 's/^/   /'
}
call() {
  echo "== $1"; timeout 15 ros2 service call "$1" std_srvs/srv/Trigger 2>&1 | command grep -E "success|message" | sed 's/^/   /'
  sleep 1; state
}

echo "== 처음"; state; drive
call /hw/start
if state | command grep -q " RUN "; then
  echo "== RUN 5 s 지켜봄 (끊김 감시 H05 등)"; sleep 5; state
fi
echo "== /estop"; ros2 topic pub --once -w 1 /estop std_msgs/msg/Empty '{}' --qos-reliability reliable >/dev/null 2>&1
sleep 1.5; state; drive
call /hw/reset
sleep 1; drive
if [ "${STOP_TEST:-1}" = 1 ]; then call /hw/start; call /hw/stop; fi
sleep 1; kill $EVP 2>/dev/null
echo "== /mission/events (H 행)"; command grep -E "reason|from_state|to_state" "$EV" | paste - - - | sed 's/^/   /' | head -20

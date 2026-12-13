#!/usr/bin/env bash
# OpenCR 펌웨어 복구 (가이드 1.2절). 2026-12-09 S1, 12-10 사본: PI_IP 필수·호스트 키 별칭. 단계를 나눈다:
#   bash opencr_recover.sh preview   읽기만: tmux·ROS 프로세스·/dev/ttyACM0 사용, 도구·파일, update.sh 앞부분, dynamixel_sdk(python) 유무
#   bash opencr_recover.sh run (12-10: 막음, opencr_flash_pc.sh 사용)       [승인] 조건 확인(/dev/ttyACM0 연 프로세스 없음, bringup tmux 없음) → update.sh 한 번(재시도 없음)
#                                     → 성공하면 ID 200 핑(읽기만, 쓰기 없음)으로 Model Number 확인(20480)
#   bash opencr_recover.sh ping      ID 200 핑만 다시(읽기만)
# 로그: ~/GIT/LogiCat/real_2026-12-10/logs/opencr_*.log (PC), Pi ~/opencr_update_<시각>.log
set -u
mode=${1:-preview}
PI_USER=${PI_USER:-windforce08}; PI_NAME=${PI_NAME:-windforce08-rbp4.local}; : "${PI_IP:?PI_IP=<Pi 주소> 를 앞에 붙인다}"
L=/home/pa31/GIT/LogiCat/real_2026-12-10/logs/opencr_${mode}_$(date +%H%M%S).log
exec > >(tee -a "$L") 2>&1
echo "# $(date '+%F %T') opencr_recover.sh $mode"
host=$PI_NAME; timeout 3 getent hosts "$PI_NAME" >/dev/null || host=$PI_IP
PI="$PI_USER@$host"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5 -o HostKeyAlias=windforce08-rbp4.local -o StrictHostKeyChecking=yes "$PI")
"${SSH[@]}" true || { echo "접속 실패: $PI"; exit 1; }
echo "접속: $PI"

# ID 200(OpenCR) 핑: 프로토콜 2.0, 1 Mbps. 핑 명령만 보낸다(제어 표 쓰기 없음).
ping_opencr() {
  "${SSH[@]}" 'source /opt/ros/lyrical/setup.bash >/dev/null 2>&1; source ~/LogiCat/install/setup.bash >/dev/null 2>&1
python3 - <<"EOF"
import sys
try:
    from dynamixel_sdk import PortHandler, PacketHandler
except Exception as e:
    print("dynamixel_sdk(python) 없음:", e, "→ Model Number는 A단계 bringup 로그로 확인"); sys.exit(2)
port = PortHandler("/dev/ttyACM0"); pk = PacketHandler(2.0)
if not port.openPort() or not port.setBaudRate(1000000):
    print("포트를 못 엶: /dev/ttyACM0"); sys.exit(3)
model, res, err = pk.ping(port, 200)
port.closePort()
if res != 0:
    print("ID 200 응답 없음:", pk.getTxRxResult(res)); sys.exit(4)
print("ID 200 Model Number", model, "(정상 20480)" if model == 20480 else "(**20480 아님**)")
sys.exit(0 if model == 20480 else 5)
EOF'
}

check_free() {
  "${SSH[@]}" '
echo "-- tmux"; tmux ls 2>&1
echo "-- /dev/ttyACM0"; ls -l /dev/ttyACM0 2>&1
busy=0
for d in /proc/[0-9]*; do
  if ls -l "$d/fd" 2>/dev/null | grep -q ttyACM0; then busy=1; echo "  열림: $(basename "$d") $(tr "\0" " " < "$d/cmdline" | cut -c1-150)"; fi
done
command -v fuser >/dev/null && fuser /dev/ttyACM0 2>/dev/null | grep -q "[0-9]" && { busy=1; echo "  fuser: 사용 중"; fuser -v /dev/ttyACM0 2>&1 | head; }
tmux has-session -t bringup 2>/dev/null && { busy=1; echo "  bringup tmux 있음"; }
pgrep -af "[r]os2 |[w]izard|[D]ynamixel" | cut -c1-150
exit $busy'
}

case $mode in
  preview)
    check_free; r=$?; echo "조건(ttyACM0 비어 있음·bringup 없음): $([ $r = 0 ] && echo 맞음 || echo **안 맞음**)"
    "${SSH[@]}" 'ls -l ~/opencr_firmwares/opencr_update/ 2>&1 | head -20; md5sum ~/opencr_firmwares/opencr_update/turtlebot3_manipulation.opencr 2>&1; echo "---- update.sh 1-80"; sed -n 1,80p ~/opencr_firmwares/opencr_update/update.sh 2>&1'
    "${SSH[@]}" 'source /opt/ros/lyrical/setup.bash >/dev/null 2>&1; source ~/LogiCat/install/setup.bash >/dev/null 2>&1; python3 -c "import dynamixel_sdk, os; print(\"dynamixel_sdk(python):\", os.path.dirname(dynamixel_sdk.__file__))" 2>&1 | tail -1'
    ;;
  run)
    echo "Pi(aarch64)에는 armhf 업로더가 안 돌고 ~/opencr_firmwares 도 없다 (12-09 확인)."
    echo "→ OpenCR USB 를 PC 에 꽂고: bash ~/GIT/LogiCat/real_2026-12-10/opencr_flash_pc.sh preview / run"
    exit 2
    ;;
  ping)
    ping_opencr; echo "ping rc=$?"
    sleep 1; check_free; r=$?; echo "남은 사용: $([ $r = 0 ] && echo 없음 || echo **있음: A가 막힘, 보고**)"
    ;;
  *) echo "사용: $0 preview|run|ping"; exit 2 ;;
esac

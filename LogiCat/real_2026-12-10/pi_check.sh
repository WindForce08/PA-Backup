#!/usr/bin/env bash
# Pi 켠 뒤 한 번에 보는 점검 — 읽기만 (Pi 에 쓰지 않고, 띄우거나 끄지 않는다). 2026-12-10
#   PI_IP=<주소> bash ~/GIT/LogiCat/real_2026-12-10/pi_check.sh
# 1) 접속·시계 차이·직렬 장치·tmux·ROS (pi_read.sh)
# 2) 디스크, apt hold 수, 압축 영상 플러그인, 지도, 위치 추정 START
# 3) OpenCR ID 200 핑 (bringup 이 없을 때만, 핑 패킷만 보냄) → 20480 이면 펌웨어 복구 필요 없음
# 4) Pi src 와 최신 main 비교 (pi_sync.sh preview)
set -u
D=/home/pa31/GIT/LogiCat/real_2026-12-10
: "${PI_IP:?PI_IP=<Pi 주소> 를 앞에 붙인다 (bash $D/pi_find.sh)}"
L=$D/logs/pi_check_$(date +%H%M%S).log; mkdir -p "$D/logs"
exec > >(tee -a "$L") 2>&1
echo "# $(date '+%F %T') pi_check.sh PI_IP=$PI_IP  로그 $L"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5 -o HostKeyAlias=windforce08-rbp4.local -o StrictHostKeyChecking=yes "windforce08@$PI_IP")

echo; echo "######## 1) 기본 점검"
PI_IP=$PI_IP bash "$D/pi_read.sh" || { echo "**접속 실패: 멈춤**"; exit 1; }

echo; echo "######## 2) Pi 환경"
"${SSH[@]}" '
echo "-- 디스크 (홈)"; df -h ~ | tail -1
echo "-- apt hold 수 (12-09 에 사용자가 23개 걸어 둠, 업그레이드 금지)"; apt-mark showhold 2>/dev/null | wc -l
echo "-- 압축 영상 플러그인 (/detect 가 compressed 토픽을 받음)"
dpkg -l 2>/dev/null | awk "/^ii/ && /image-transport-plugins|compressed-image-transport|compressed-depth-image-transport/ {print \"  \"\$2\" \"\$3}" | head
echo "-- 지도"; ls -l ~/maps/ 2>&1 | tail -n +2 | head
echo "-- 위치 추정 설정 (my_robot.env, START 는 로봇 놓은 자리에 맞춰야 함)"
grep -n -E "START|MAP|WS_SETUP" ~/LogiCat/src/yawcomp_localization_kit/config/my_robot.env 2>&1 | head
echo "-- .bashrc 의 ROS 설정 (waffle_mpx 를 먼저 잡는 줄이 있으면 bringup 은 새 tmux bash -c 로)"
grep -n -E "ROS_DOMAIN_ID|ROS_STATIC_PEERS|waffle_mpx|LogiCat/install|lyrical" ~/.bashrc | head
'

echo; echo "######## 3) OpenCR"
if "${SSH[@]}" 'tmux has-session -t bringup 2>/dev/null || pgrep -f "[r]os2 launch" >/dev/null'; then
  echo "bringup 또는 ros2 launch 가 떠 있어 핑을 하지 않음 (bringup 로그의 'OpenCR Model Number' 로 확인)"
  "${SSH[@]}" 'grep -a -h "Model Number" ~/bringup_$(date +%Y%m%d)*.log 2>/dev/null | tail -2'
else
  PI_IP=$PI_IP bash "$D/opencr_recover.sh" ping
fi

echo; echo "######## 4) Pi 코드 판 (최신 main 과 비교)"
PI_IP=$PI_IP bash "$D/pi_sync.sh" preview
echo; echo "# 끝 $(date +%T). 이 점검은 Pi 에 아무것도 쓰지 않았다."

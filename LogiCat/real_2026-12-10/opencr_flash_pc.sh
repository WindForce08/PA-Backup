#!/usr/bin/env bash
# OpenCR 펌웨어를 PC 에서 올린다 (12-09 15:35 과 같은 방법) — 2026-12-10
#   bash opencr_flash_pc.sh preview   읽기만: PC 에 꽂힌 직렬 장치 중 OpenCR(0483:5740) 찾기, 쓰는 프로세스, 펌웨어 md5
#   bash opencr_flash_pc.sh run       [승인] OpenCR 이 하나만 보이고 아무도 안 쓸 때만 update.sh 한 번 (재시도 없음)
# 순서: Pi 점검(pi_check.sh)에서 ID 200 이 20480 으로 답하지 않을 때만 한다.
#       로봇 전원은 켠 채(OpenCR 전원), OpenCR USB 를 Pi 에서 빼서 PC 에 꽂는다. 끝나면 다시 Pi 에 꽂는다.
set -u
D=/home/pa31/GIT/LogiCat/real_2026-12-10
T=/home/pa31/GIT/LogiCat/real_2026-12-09/s1/opencr_update_pc/opencr_update
FW=turtlebot3_manipulation.opencr
MD5_OK=3cdd69c7c50a7dc945192b28391d5a88     # 12-09 에 올려서 정상 확인한 파일 (V230127R1, CRC DA11C4)
mode=${1:-preview}
mkdir -p "$D/logs"; L=$D/logs/opencr_flash_pc_${mode}_$(date +%H%M%S).log
exec > >(tee -a "$L") 2>&1
echo "# $(date '+%F %T') opencr_flash_pc.sh $mode"

find_opencr() {   # OpenCR 으로 보이는 /dev/ttyACM* 를 한 줄에 하나씩
  for d in /dev/ttyACM*; do
    [ -e "$d" ] || continue
    v=$(udevadm info -q property -n "$d" 2>/dev/null | sed -n 's/^ID_VENDOR_ID=//p'); m=$(udevadm info -q property -n "$d" 2>/dev/null | sed -n 's/^ID_MODEL_ID=//p')
    [ "$v:$m" = "0483:5740" ] && echo "$d"
  done
}
show() {
  echo "== PC 직렬 장치"; ls -l /dev/ttyACM* /dev/ttyUSB* 2>&1
  for d in /dev/ttyACM*; do [ -e "$d" ] && udevadm info -q property -n "$d" | grep -E '^ID_(VENDOR|MODEL|SERIAL_SHORT|VENDOR_ID|MODEL_ID)=' | sed "s#^#  $d #"; done
  echo "== OpenCR 후보: $(find_opencr | tr '\n' ' ')"
  echo "== 쓰는 프로세스"; for d in $(find_opencr); do fuser -v "$d" 2>&1 | tail -n +2; done; echo "  (없으면 빈 줄)"
  echo "== 펌웨어"; ( cd "$T" && md5sum "$FW" ) ; echo "  기대 md5 $MD5_OK"
}

case $mode in
  preview) show ;;
  run)
    show
    mapfile -t devs < <(find_opencr)
    [ ${#devs[@]} = 1 ] || { echo "**OpenCR 이 ${#devs[@]} 개 보임 (1 개여야 함): 멈춤**"; exit 10; }
    dev=${devs[0]}
    fuser "$dev" >/dev/null 2>&1 && { echo "**$dev 를 쓰는 프로세스 있음: 멈춤**"; exit 11; }
    [ "$(cd "$T" && md5sum "$FW" | cut -d' ' -f1)" = "$MD5_OK" ] || { echo "**펌웨어 md5 다름: 멈춤**"; exit 12; }
    echo "== $(date +%T) update.sh $dev $FW (한 번만)"
    ( cd "$T" && ./update.sh "$dev" "$FW" ); rc=$?
    echo "== $(date +%T) rc=$rc"
    echo "확인: 출력에 '[OK] CRC Check' 두 값이 같고 '[OK] Download', '[OK] jump_to_fw' 가 있어야 한다."
    echo "다음: USB 를 Pi 에 다시 꽂고 PI_IP=<주소> bash $D/opencr_recover.sh ping → 'ID 200 Model Number 20480'"
    ;;
  *) echo "사용: $0 preview|run"; exit 2 ;;
esac

#!/usr/bin/env bash
# TeamRobot URDF 만들기: make_urdf.py (FreeCAD 1.1.4, 창 없이) -> check_urdf (ROS 2) -> Isaac Lab USD 변환은 ../IsaacLab/run_isaac.sh
#   사용: ./run_urdf.sh   (먼저 ../6WD_Chassis/run_build.sh 로 urdf_source.json 을 만들어야 함)
# 이 PC 에서 원인 불명의 SIGKILL(137)이 가끔 나서, 그 경우에만 다시 실행한다 (최대 4번).
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
FREECAD="${FREECAD:-$HOME/Application/FreeCAD_1.1.4-Linux-x86_64-py311.AppImage}"
WORK="$(mktemp -d)"; mkdir -p "$WORK/fchome"
[ -f "$HERE/urdf_source.json" ] || { echo "urdf_source.json 없음 - ../6WD_Chassis/run_build.sh 먼저"; exit 1; }
for attempt in 1 2 3 4; do
  (cd "$WORK" && FREECAD_USER_HOME="$WORK/fchome" QT_QPA_PLATFORM=offscreen \
    timeout 1800 "$FREECAD" "$HERE/make_urdf.py" > "$WORK/make_urdf.out" 2>&1)
  code=$?
  if grep -q "^완료" "$HERE/make_urdf.log"; then echo "[make_urdf.py] 완료 (시도 $attempt)"; break; fi
  echo "[make_urdf.py] 미완료 (종료 코드 $code, 시도 $attempt) - $HERE/make_urdf.log"
  [ "$code" -eq 137 ] || exit 1
done
grep -q "^완료" "$HERE/make_urdf.log" || exit 1
if command -v check_urdf > /dev/null || [ -x /opt/ros/lyrical/bin/check_urdf ]; then
  CU="$(command -v check_urdf || echo /opt/ros/lyrical/bin/check_urdf)"
  (cd "$HERE" && "$CU" teamrobot.urdf > "$HERE/check_urdf.log" 2>&1) && echo "[check_urdf] 통과" || { echo "[check_urdf] 실패 - check_urdf.log"; exit 1; }
fi
rm -rf "$WORK"

#!/bin/bash
# 손목 롤: FreeCAD 모델·검사·STL·장착 정보 JSON -> 요약 그림 -> Bambu 3MF + 슬라이스 검사
# 사용: ./run_build.sh   (FreeCAD 1.1 AppImage 는 환경 변수 FREECAD_APPIMAGE 로 바꿀 수 있음)
# 이 PC 에서 원인 불명의 SIGKILL(137)이 가끔 나서 (6WD_Chassis/run_build.sh 와 같음) 그 경우에만 다시 실행한다 (최대 4번).
# 실행 중에는 다른 FreeCAD 를 같이 돌리지 않는 것이 좋다
set -u
cd "$(dirname "$0")"
APP=${FREECAD_APPIMAGE:-$HOME/Application/FreeCAD_1.1.4-Linux-x86_64-py311.AppImage}
for attempt in 1 2 3 4; do
  FCHOME=$(mktemp -d)
  FREECAD_USER_HOME=$FCHOME QT_QPA_PLATFORM=offscreen systemd-run --user --scope -q -p MemoryMax=16G \
      timeout 3600 "$APP" make_wrist_roll.py > /dev/null 2>&1
  code=$?
  rm -rf "$FCHOME"
  grep -q '결과: 통과' build.log && break
  echo "모델 미완료 (종료 코드 $code, 시도 $attempt): $(tail -1 build.log)"
  [ "$code" -eq 137 ] || exit 1
done
tail -1 build.log
grep -q '결과: 통과' build.log || { echo '모델 검사 실패 (build.log)'; exit 1; }
python3 make_roll_sheet.py
python3 make_roll_3mf.py --check

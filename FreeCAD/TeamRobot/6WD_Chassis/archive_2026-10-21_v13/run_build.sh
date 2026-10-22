#!/usr/bin/env bash
# TeamRobot 6WD 하판 모델 생성 + 독립 검사 (FreeCAD 1.1.4 AppImage, 창 없이 실행)
#   사용: ./run_build.sh            (FREECAD 환경 변수로 AppImage 경로 변경 가능)
# 이 PC 에서 원인 불명의 SIGKILL(종료 코드 137)이 가끔 발생해서, 그 경우에만 다시 실행한다 (최대 4번).
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
FREECAD="${FREECAD:-$HOME/Application/FreeCAD_1.1.4-Linux-x86_64-py311.AppImage}"
WORK="$(mktemp -d)"; mkdir -p "$WORK/fchome"
run() {   # $1 = 스크립트, $2 = 완료 표시 문자열, $3 = 로그
  for attempt in 1 2 3 4; do
    (cd "$WORK" && FREECAD_USER_HOME="$WORK/fchome" QT_QPA_PLATFORM=offscreen \
      timeout 1800 "$FREECAD" "$HERE/$1" > "$WORK/${1%.py}.out" 2>&1)
    code=$?
    if grep -q "$2" "$HERE/$3"; then echo "[$1] 완료 (시도 $attempt)"; return 0; fi
    echo "[$1] 미완료 (종료 코드 $code, 시도 $attempt) - 로그: $HERE/$3, FreeCAD 출력: $WORK/${1%.py}.out"
    [ "$code" -eq 137 ] || return 1
  done
  return 1
}
run build_rover.py "^완료" build_rover.log || exit 1
run verify_outputs.py "^종합" verify_outputs.log || exit 1
# STL -> Bambu Studio 3MF (3MF/). Bambu Studio AppImage 가 있으면 모든 판을 슬라이스해서 검사 (3MF/slice_report.txt)
CHECK=""; { [ -n "${BAMBU:-}" ] || ls "$HOME"/Application/BambuStudio*.AppImage > /dev/null 2>&1; } && CHECK="--check"
python3 "$HERE/make_print_3mf.py" $CHECK > "$WORK/make_print_3mf.out" 2>&1 || { echo "[make_print_3mf.py] 실패 - $WORK/make_print_3mf.out"; tail -5 "$WORK/make_print_3mf.out"; exit 1; }
echo "[make_print_3mf.py] 완료 ${CHECK:+(Bambu Studio 슬라이스 검사 통과)}"
grep -E "자동 검사 종합" "$HERE/build_rover.log"; grep -E "^종합" "$HERE/verify_outputs.log"
rm -rf "$HERE/__pycache__"

#!/usr/bin/env bash
# TeamRobot Isaac Sim 6.1 / Isaac Lab 3.0 실행기 (설치된 ~/pa-course/IsaacLab-6.1/.venv 를 그대로 씀 - 새로 설치하지 않음).
# 모두 창 없이 (헤드리스), 저사양 (8 GB GPU) 기본값.
#   ./run_isaac.sh convert                URDF (../URDF/teamrobot.urdf) -> USD (usd/teamrobot/teamrobot.usda)
#   ./run_isaac.sh check [--image]        물리 확인: 로봇 1대 가만히·직진·제자리 회전·팔 움직임 (sim_check.json)
#   ./run_isaac.sh train [환경 수] [반복]  주행 과제 PPO 학습 (기본 64 환경, 300 반복) -> logs/rsl_rl/teamrobot_drive/
#   ./run_isaac.sh play [환경 수]          최근 체크포인트 재생
# 다른 Isaac Lab 폴더: ISAACLAB_DIR=/경로 ./run_isaac.sh ...
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
LAB="${ISAACLAB_DIR:-$HOME/pa-course/IsaacLab-6.1}"
export HEADLESS=1   # Isaac Lab 3.0 은 --headless 옵션이 없고, --viz 를 안 주거나 HEADLESS=1 이면 창 없이 실행
PY="$LAB/.venv/bin/python"
[ -x "$PY" ] || { echo "Isaac Lab Python 없음: $PY"; exit 1; }
cd "$HERE"
case "${1:-}" in
  convert) "$PY" convert_urdf.py ;;
  check)   shift; "$PY" sim_check.py "$@" ;;
  train)   "$PY" train.py --task TeamRobot-Drive-Direct --num_envs "${2:-64}" --max_iterations "${3:-300}" --viz none ;;
  play)    "$PY" play.py --task TeamRobot-Drive-Direct --num_envs "${2:-4}" --checkpoint latest --viz none ;;
  *) sed -n 2,8p "$0"; exit 2 ;;
esac

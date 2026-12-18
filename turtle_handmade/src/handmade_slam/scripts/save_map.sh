#!/usr/bin/env bash
# 지금 /map 을 pgm(그림) + yaml(해상도·원점) 두 파일로 저장한다.
#   ros2 run handmade_slam save_map.sh                     → ./map_YYYYmmdd_HHMMSS.{pgm,yaml}
#   ros2 run handmade_slam save_map.sh src/handmade_slam/maps/room1
# 실물 로봇이면 USE_SIM_TIME=false 를 앞에 붙인다.
set -euo pipefail

out="${1:-map_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$(dirname "$out")"

ros2 run nav2_map_server map_saver_cli -f "$out" \
  --ros-args -p use_sim_time:="${USE_SIM_TIME:-true}"

echo "저장함: ${out}.pgm  ${out}.yaml"

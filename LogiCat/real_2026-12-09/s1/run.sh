#!/usr/bin/env bash
# PC에서 오래 도는 프로세스(Cartographer, real.launch, 대시보드 등)를 따로 띄운다.
# 사용: run.sh <이름> <명령...>     끄기: stop.sh <이름>   (터미널에서 Ctrl+C를 누른 것과 같은 SIGINT)
# PC에 tmux가 없어서 만든 것. 백그라운드로 띄우면 SIGINT가 무시되는 문제가 있어(12-09 오전 run172.sh),
# 새 세션(setsid)에서 SIGINT·SIGTERM을 기본 동작으로 되돌린 뒤 명령을 실행한다.
set -u
: "${S1:?먼저 source env.bash}"
name=$1; shift
d=$S1/logs
pidf=$d/$name.pgid
if [[ -f $pidf ]] && kill -0 -- -"$(cat "$pidf")" 2>/dev/null; then
  echo "$name 은 이미 실행 중이다 (pgid $(cat "$pidf"))"; exit 1
fi
log=$d/${name}_$(date +%H%M%S).log
echo "# $(date '+%F %T') ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_STATIC_PEERS=${ROS_STATIC_PEERS:-} : $*" > "$log"
setsid python3 -c 'import os, signal, sys
signal.signal(signal.SIGINT, signal.SIG_DFL); signal.signal(signal.SIGTERM, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])' "$@" >>"$log" 2>&1 </dev/null &
pid=$!
pg=$(ps -o pgid= -p "$pid" | tr -d ' ')
echo "$pg" > "$pidf"
ln -sf "$(basename "$log")" "$d/$name.log"
echo "$name 띄움: pid $pid, pgid $pg, 로그 $log"

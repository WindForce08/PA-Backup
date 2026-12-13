#!/usr/bin/env bash
# run.sh로 띄운 PC 프로세스를 Ctrl+C처럼(SIGINT, 프로세스 그룹 전체) 끈다.
# 사용: stop.sh <이름> [기다릴 초, 기본 30]
# 시간 안에 안 끝나면 남은 프로세스만 보여 주고 더 하지 않는다(SIGTERM은 사람이 판단).
# Pi bringup에는 쓰지 않는다: Pi는 tmux send-keys C-c.
set -u
: "${S1:?먼저 source env.bash}"
name=$1; wait_s=${2:-30}
pidf=$S1/logs/$name.pgid
[[ -f $pidf ]] || { echo "$name: pgid 파일 없음"; exit 1; }
pg=$(cat "$pidf")
if ! kill -0 -- -"$pg" 2>/dev/null; then echo "$name 은 이미 끝나 있다"; rm -f "$pidf"; exit 0; fi
kill -INT -- -"$pg"
for ((i = 1; i <= wait_s; i++)); do
  if ! kill -0 -- -"$pg" 2>/dev/null; then echo "$name 끝남 (${i} s)"; rm -f "$pidf"; exit 0; fi
  sleep 1
done
echo "$name 이 ${wait_s} s 안에 안 끝났다. 남은 프로세스:"
pgrep -g "$pg" -a
exit 2

#!/usr/bin/env bash
# Pi 읽기만 하는 점검 (2026-12-09 S1, 12-10 사본: PI_IP 필수·호스트 키 별칭). Pi에 아무것도 쓰지 않고, 아무것도 띄우거나 끄지 않는다.
#   1) 접속(이름 → 안 되면 IP)  2) PC와 시계 차이(기준 0.1 s 안)  3) /dev/ttyACM0·ttyUSB0을 쓰는 프로세스
#   4) tmux 세션·ROS 관련 프로세스(OpenCR 복구 전에는 /dev/ttyACM0을 쓰는 것이 없어야 한다)
# 사용: bash ~/GIT/LogiCat/real_2026-12-10/pi_read.sh        (주소가 바뀌었으면 PI_IP=<주소> 를 앞에)
# 시험용: PI_HOST=local 이면 ssh 대신 이 PC의 bash로 같은 명령을 돈다(시계 차이 ≈ 0 이 나와야 함).
set -u
PI_USER=${PI_USER:-windforce08}
PI_NAME=${PI_NAME:-windforce08-rbp4.local}
: "${PI_IP:?PI_IP=<Pi 주소> 를 앞에 붙인다}"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=5 -o HostKeyAlias=windforce08-rbp4.local -o StrictHostKeyChecking=yes)

if [[ ${PI_HOST:-} == local ]]; then
  RUN=(bash -c)
  echo "== 시험 모드: 이 PC에서 돈다"
else
  host=""
  if timeout 3 getent hosts "$PI_NAME" >/dev/null; then host=$PI_NAME; fi
  if [[ -z $host ]]; then
    echo "이름 $PI_NAME 못 찾음 → IP $PI_IP 로 시도"
    host=$PI_IP
  fi
  if ! ssh "${SSH_OPTS[@]}" "$PI_USER@$host" true 2>/tmp/pi_read_ssh_err.$$; then
    echo "접속 실패: $PI_USER@$host ($(tr '\n' ' ' < /tmp/pi_read_ssh_err.$$))"
    rm -f /tmp/pi_read_ssh_err.$$
    ping -c 2 -W 1 "$PI_IP" 2>&1 | tail -2
    exit 1
  fi
  rm -f /tmp/pi_read_ssh_err.$$
  echo "== 접속됨: $PI_USER@$host"
  RUN=(ssh "${SSH_OPTS[@]}" "$PI_USER@$host")
fi

echo "== 시계 차이 (Pi − PC, 10번 중 왕복이 가장 짧은 것)"
python3 - "${RUN[@]}" <<'EOF'
import subprocess, sys, time
cmd = sys.argv[1:] + ['while read l; do date +%s.%N; done']
p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
best = None
for _ in range(10):
    t0 = time.time()
    p.stdin.write('x\n'); p.stdin.flush()
    line = p.stdout.readline()
    t1 = time.time()
    if not line:
        print('  응답 없음'); break
    rtt = t1 - t0
    off = float(line) - (t0 + t1) / 2
    if best is None or rtt < best[0]:
        best = (rtt, off)
    time.sleep(0.1)
p.stdin.close(); p.wait(timeout=5)
if best:
    rtt, off = best
    ok = abs(off) + rtt / 2 < 0.1
    print(f'  차이 {off*1000:+.1f} ms (오차 ±{rtt*500:.1f} ms) → {"통과(0.1 s 안)" if ok else "**넘음: 시계 맞추기 필요 (사람/승인)**"}')
EOF

echo "== 장치·프로세스 (읽기만)"
"${RUN[@]}" '
echo "-- 시각·켜진 시간"; date "+%F %T %Z"; uptime
echo "-- 시계 동기화"; (timedatectl show -p NTPSynchronized -p TimeUSec 2>/dev/null || timedatectl 2>/dev/null) | head -5
echo "-- 장치"; ls -l /dev/ttyACM* /dev/ttyUSB* 2>&1
echo "-- /dev/ttyACM0·ttyUSB0을 연 프로세스 (내 사용자 것만 보임)"
found=0
for d in /proc/[0-9]*; do
  if ls -l "$d/fd" 2>/dev/null | grep -q -E "ttyACM0|ttyUSB0"; then
    found=1; echo "  $(basename "$d") $(tr "\0" " " < "$d/cmdline" | cut -c1-160)"
  fi
done
[ $found = 0 ] && echo "  없음"
command -v fuser >/dev/null && { echo "-- fuser"; fuser -v /dev/ttyACM0 /dev/ttyUSB0 2>&1 | head; }
echo "-- tmux 세션"; tmux ls 2>&1
echo "-- ROS·OpenCR 관련 프로세스"
ps_ros=$(pgrep -af "(^|/)ros2 |/opt/ros/|/install/|update[.]sh|opencr|[Dd]ynamixel|[Ww]izard" | grep -v -E "pgrep|bash -c" | cut -c1-160)
echo "${ps_ros:-  없음}"
echo "-- 이 셸의 ROS_DOMAIN_ID (.bashrc 기준): ${ROS_DOMAIN_ID:-없음}"
'

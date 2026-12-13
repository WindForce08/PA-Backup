#!/usr/bin/env bash
# 우리 Pi(windforce08-rbp4) 주소 찾기 — 읽기만. 2026-12-10
#   bash pi_find.sh            이름(mDNS)·예전 주소·ARP 표에서 찾는다
#   bash pi_find.sh --sweep    + 10.2.150.0/23 에 ping 한 번씩 보낸 뒤 ssh(22) 열린 기기를 확인한다 (공용 와이파이, 1분쯤)
# 판정: ssh 호스트 키가 PC known_hosts 의 windforce08-rbp4.local 키와 같아야 우리 Pi다 (HostKeyAlias).
#       키가 다르면 접속하지 않고 넘어간다 (다른 기기에 로그인 시도 안 함).
set -u
USER_=windforce08
is_our_pi() {   # $1 = 주소. 호스트 키만 맞춰 보고 hostname 을 읽는다
  timeout 8 ssh -o BatchMode=yes -o ConnectTimeout=4 -o HostKeyAlias=windforce08-rbp4.local \
    -o StrictHostKeyChecking=yes "$USER_@$1" hostname 2>/dev/null
}
try() {
  local ip=$1
  timeout 2 bash -c "</dev/tcp/$ip/22" 2>/dev/null || return 1
  local h; h=$(is_our_pi "$ip") || { echo "  $ip: ssh 열림, 우리 Pi 키 아님"; return 1; }
  echo "찾음: $ip (hostname $h)"; echo "→ 다음: PI_IP=$ip bash ~/GIT/LogiCat/real_2026-12-10/pi_check.sh"; exit 0
}
echo "== 이름"; a=$(timeout 3 getent hosts windforce08-rbp4.local | awk '{print $1}'); [ -n "$a" ] && try "$a"; echo "  이름 안 풀림 또는 아님"
echo "== 예전 주소"; for ip in 10.2.150.204 10.2.150.253 10.2.150.79 ${PI_HINTS:-}; do try $ip; done
echo "== ARP 표의 Raspberry Pi 제조사 주소"
while read ip _ _ _ mac _; do echo "  $ip $mac"; try "$ip"; done < <(ip neigh | grep -iE 'lladdr (dc:a6:32|e4:5f:01|d8:3a:dd|b8:27:eb|2c:cf:67|28:cd:c1|88:a2:9e)')
if [ "${1:-}" = --sweep ]; then
  echo "== 10.2.150.0/23 한 바퀴 (ping 1번씩)"
  for n in 150 151; do for i in $(seq 1 254); do ping -c1 -W1 10.2.$n.$i >/dev/null 2>&1 & done; wait; done
  while read ip _ _ _ mac _; do echo "  RPi: $ip $mac"; try "$ip"; done < <(ip neigh | grep -iE 'lladdr (dc:a6:32|e4:5f:01|d8:3a:dd|b8:27:eb|2c:cf:67|28:cd:c1|88:a2:9e)')
  echo "  RPi 제조사 주소에서 못 찾음 → ssh 열린 기기 전부 확인"
  for ip in $(ip neigh | awk '/10\.2\.15[01]\./ && /REACHABLE|STALE|DELAY/ {print $1}'); do try "$ip"; done
fi
echo "못 찾음. 로봇이 켜졌는지(부팅 1–2분), 같은 와이파이(KANT_15F)인지 확인. --sweep 로 다시."
exit 1

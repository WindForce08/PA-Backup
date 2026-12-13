# 실물 PC 터미널 설정 — 2026-12-10, 우리 로봇(windforce08-rbp4), 도메인 31
# 사용: source ~/GIT/LogiCat/real_2026-12-10/env.bash
#   PI_IP를 직접 지정하면 해당 주소를 사용한다.
if [ -z "${PI_IP:-}" ]; then
  PI_IP=$(getent ahostsv4 windforce08-rbp4.local | awk 'NR == 1 { print $1 }')
  if [ -z "$PI_IP" ]; then
    echo "env.bash: windforce08-rbp4.local 을 찾지 못했다 (bash pi_find.sh 로 찾기)" >&2; return 1
  fi
fi
# 'PI_IP=… source env.bash' 로 줘도 source 뒤에 남게 한다 (bash 의 앞 대입은 source 가 끝나면 사라진다, 12-12)
declare -gx PI_IP="$PI_IP"
case ":${AMENT_PREFIX_PATH:-}:" in
  *LogiCat-*|*waffle*) echo "env.bash: 다른 작업 공간이 이미 불러와져 있다. 새 터미널에서 다시 한다." >&2; return 1 ;;
esac
cd /home/pa31/GIT/LogiCat || return 1
source src/tools/lyrical_env.bash && source install/setup.bash || return 1
export ROS_DOMAIN_ID=31
export ROS_STATIC_PEERS=$PI_IP
export FASTDDS_DEFAULT_PROFILES_FILE=$PWD/src/tools/dev/fastdds_peers.xml
unset ROS_AUTOMATIC_DISCOVERY_RANGE
export D10=/home/pa31/GIT/LogiCat/real_2026-12-10
export S1=/home/pa31/GIT/LogiCat/real_2026-12-09/s1     # run.sh·stop.sh·estop 도구는 12-09 것을 씀
export PI=windforce08@$PI_IP
echo "env: 도메인 31, Pi $PI_IP, 공유 install"

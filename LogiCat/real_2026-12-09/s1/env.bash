# S1 실물 시험 PC 터미널 설정 — 2026-12-09, 우리 로봇, 도메인 31
# 사용: source ~/GIT/LogiCat/real_2026-12-09/s1/env.bash   (Pi 주소가 바뀌었으면 앞에 PI_IP=<주소>)
# 근거: src/docs/real-robot-bringup.md 1절. 공유 install(12-09 10:00 빌드, 5dd11c4)만 불러온다.

case ":${AMENT_PREFIX_PATH:-}:" in
  *LogiCat-sm*|*LogiCat-pr*|*LogiCat-perception*|*LogiCat-executor*|*waffle*)
    echo "env.bash: 다른 작업 공간이 이미 불러와져 있다(AMENT_PREFIX_PATH). 새 터미널에서 다시 한다." >&2
    return 1 ;;
esac

cd /home/pa31/GIT/LogiCat || return 1
source src/tools/lyrical_env.bash && source install/setup.bash || return 1
export ROS_DOMAIN_ID=31
export ROS_STATIC_PEERS=${PI_IP:-10.2.150.79}
export FASTDDS_DEFAULT_PROFILES_FILE=$PWD/src/tools/dev/fastdds_peers.xml
unset ROS_AUTOMATIC_DISCOVERY_RANGE
export S1=/home/pa31/GIT/LogiCat/real_2026-12-09/s1
export PI=windforce08@windforce08-rbp4.local

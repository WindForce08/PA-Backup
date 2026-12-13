#!/usr/bin/env bash
# Pi 판 안 나 (가이드 1.1절): Pi ~/LogiCat/src/tools/dev/real_estop.sh 한 파일만 04dc034 판으로 바꾼다. 빌드 없음.
#   bash estop_na.sh preview   읽기만: 04dc034 판 꺼내기(PC 임시 폴더), Pi 판 받아 오기, md5·diff 저장, rsync -n 미리 보기
#   bash estop_na.sh run       [승인] preview와 같은 확인 → Pi에서 옛 파일을 real_estop.sh.bak_<날짜_시각>로 복사 → rsync -c 로 교체 → md5 확인
# 공유 checkout은 git archive로 읽기만 한다(fetch·checkout 없음). 기록: s1/logs/estop_na_*.{log,diff}
set -u
mode=${1:-preview}
REV=04dc034
PI_USER=${PI_USER:-windforce08}; PI_NAME=${PI_NAME:-windforce08-rbp4.local}; PI_IP=${PI_IP:-10.2.150.204}
LOGD=/home/pa31/GIT/LogiCat/real_2026-12-09/s1/logs
T=$(date +%H%M%S)
L=$LOGD/estop_na_${mode}_$T.log
exec > >(tee -a "$L") 2>&1
echo "# $(date '+%F %T') estop_na.sh $mode"
host=$PI_NAME; timeout 3 getent hosts "$PI_NAME" >/dev/null || host=$PI_IP
PI="$PI_USER@$host"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5 "$PI")
"${SSH[@]}" true || { echo "접속 실패: $PI"; exit 1; }
REMOTE=LogiCat/src/tools/dev/real_estop.sh

E=$(mktemp -d)
git -C /home/pa31/GIT/LogiCat/src archive $REV tools/dev/real_estop.sh | tar x -C "$E" || { echo "git archive 실패"; exit 2; }
NEW=$E/tools/dev/real_estop.sh
scp -q -p -o BatchMode=yes "$PI:$REMOTE" "$E/pi_real_estop.sh" || { echo "Pi 판을 못 받음: ~/$REMOTE"; exit 3; }
echo "md5 $REV 판: $(md5sum < "$NEW" | cut -c1-32)"
echo "md5 Pi 지금: $(md5sum < "$E/pi_real_estop.sh" | cut -c1-32)   (07e77e4 판은 7dab12b6…)"
diff -u --label "pi:~/$REMOTE (지금)" --label "$REV:tools/dev/real_estop.sh" "$E/pi_real_estop.sh" "$NEW" > "$LOGD/estop_na_$T.diff"
echo "diff: $LOGD/estop_na_$T.diff ($(wc -l < "$LOGD/estop_na_$T.diff") 줄)"
if cmp -s "$E/pi_real_estop.sh" "$NEW"; then echo "이미 $REV 판과 같음: 바꿀 것 없음"; exit 0; fi
echo "-- rsync 미리 보기"; rsync -n -c -i -e "ssh -o BatchMode=yes" "$NEW" "$PI:$REMOTE"

if [ "$mode" = run ]; then
  B="$REMOTE.bak_$(date +%Y%m%d_%H%M)"
  "${SSH[@]}" "cp -p ~/$REMOTE ~/$B && ls -l ~/$B" || { echo "**백업 실패: 멈춤**"; exit 4; }
  echo "Pi 백업: ~/$B"
  rsync -c -i -e "ssh -o BatchMode=yes" "$NEW" "$PI:$REMOTE" || { echo "**교체 실패: 멈춤**"; exit 5; }
  got=$("${SSH[@]}" "md5sum < ~/$REMOTE" | cut -c1-32); want=$(md5sum < "$NEW" | cut -c1-32)
  "${SSH[@]}" "ls -l ~/$REMOTE"
  [ "$got" = "$want" ] && echo "교체 확인: Pi md5 $got = $REV 판" || { echo "**md5 다름: Pi $got, 기대 $want**"; exit 6; }
  "${SSH[@]}" "bash -n ~/$REMOTE" && echo "문법 확인(bash -n) 통과"
fi
rm -rf "$E"

#!/usr/bin/env bash
# Pi ~/LogiCat/src 를 PC git 판(기본 origin/main)으로 맞춘다 — 2026-12-10
#   bash pi_sync.sh preview         읽기만: Pi src 판 기록, 바뀔 파일(패키지별), Pi에만 있는 파일, 패키지별 빌드 여부
#   bash pi_sync.sh run             [승인] Pi src 백업(tar.gz) → rsync -c (Pi 파일은 지우지 않음) → .from_commit_sync 기록
#   bash pi_sync.sh build PKG...    (JOBS=동시 컴파일 수, 기본 1: Pi4 스왑 없음, planning_master 한 파일이 2 GB) [승인] Pi 에서 colcon build --packages-select PKG... (install 이 심볼릭이면 --symlink-install)
# 환경: PI_IP=<주소> (필수), REF=<커밋·브랜치> (기본 origin/main), OVERLAY="폴더 …" (그 폴더는 작업 트리 판, 미커밋 포함)
#       시험: PI_IP=local LOCAL_WS=<작업 공간 폴더> 이면 ssh 대신 이 PC 폴더에 한다.
# 지키는 것: Pi 쪽 파일은 지우지 않는다. 덮지 않는 것 = .from_commit*, *.bak_*, yawcomp_localization_kit/config/my_robot.env*,
#           __pycache__. bringup·loc tmux 가 떠 있으면 run·build 는 멈춘다.
set -u
D=/home/pa31/GIT/LogiCat/real_2026-12-10
REPO=/home/pa31/GIT/LogiCat/src
mode=${1:-preview}; shift || true
: "${PI_IP:?PI_IP=<Pi 주소> 를 앞에 붙인다}"
REF=${REF:-origin/main}
C=$(git -C "$REPO" rev-parse --short=7 "$REF^{commit}") || exit 1
mkdir -p "$D/logs"
L=$D/logs/pi_sync_${mode}_$(date +%H%M%S).log
exec > >(tee -a "$L") 2>&1
echo "# $(date '+%F %T') pi_sync.sh $mode REF=$REF ($C) PI_IP=$PI_IP  로그 $L"

SRC=$D/pi_src_$C
if [ ! -d "$SRC" ]; then
  rm -rf "$SRC.tmp"; mkdir -p "$SRC.tmp" && git -C "$REPO" archive "$C" | tar -x -C "$SRC.tmp" && mv "$SRC.tmp" "$SRC" || exit 1
fi
# OVERLAY="폴더 …" (2026-12-11): 그 폴더들은 커밋 판 대신 PC 작업 트리 파일(미커밋 포함)을 올린다.
#   git 이 추적하는 파일만 (git ls-files), 작업 트리에서 지운 파일은 빠진다. 판 기록에 +wt 와 diff 해시를 남긴다.
if [ -n "${OVERLAY:-}" ]; then
  WT=$(git -C "$REPO" diff "$C" -- $OVERLAY | md5sum | cut -c1-7)
  SRC2=$D/pi_src_${C}_wt$WT
  if [ ! -d "$SRC2" ]; then
    rm -rf "$SRC2.tmp"; cp -a "$SRC" "$SRC2.tmp" || exit 1
    for o in $OVERLAY; do rm -rf "$SRC2.tmp/$o"; done
    git -C "$REPO" ls-files -z -- $OVERLAY | (cd "$REPO" && xargs -0 -I{} sh -c '[ -e "{}" ] && cp --parents -a "{}" "$0"' "$SRC2.tmp") \
      && mv "$SRC2.tmp" "$SRC2" || exit 1
  fi
  echo "OVERLAY: $OVERLAY 은 작업 트리 판 (diff 해시 $WT, 커밋 $C 와 다른 파일: $(git -C "$REPO" diff --name-only "$C" -- $OVERLAY | wc -l)개)"
  SRC=$SRC2; C="${C}+wt$WT"
fi
EXCL=(--exclude '.from_commit*' --exclude '*.bak_*' --exclude 'yawcomp_localization_kit/config/my_robot.env*' --exclude '__pycache__/')

if [ "$PI_IP" = local ]; then
  WS=${LOCAL_WS:?}; RUN=(bash -c); RS=(rsync); DEST=$WS/src/
else
  SSHO=(-o BatchMode=yes -o ConnectTimeout=5 -o HostKeyAlias=windforce08-rbp4.local -o StrictHostKeyChecking=yes)
  RUN=(ssh -n "${SSHO[@]}" "windforce08@$PI_IP"); WS='~/LogiCat'
  RS=(rsync -e "ssh ${SSHO[*]}"); DEST=windforce08@$PI_IP:LogiCat/src/
  "${RUN[@]}" true || { echo "접속 실패 (주소·호스트 키 확인: bash $D/pi_find.sh)"; exit 1; }
fi

# Pi src 에 이미 있는 맨 위 폴더만 맞춘다 (Pi 는 필요한 패키지만 가진 부분 사본). ALL=1 이면 저장소 전체.
if [ "${ALL:-0}" = 1 ]; then ONLY=()
else
  mapfile -t PIDIRS < <("${RUN[@]}" "cd $WS/src && find . -mindepth 1 -maxdepth 1 -type d ! -name '.*' -printf '%f\n'" | sort)
  [ ${#PIDIRS[@]} -gt 0 ] || { echo "**Pi src 폴더 목록을 못 읽음: 멈춤**"; exit 1; }
  ONLY=(); for d in "${PIDIRS[@]}"; do ONLY+=(--include "/$d/***"); done; ONLY+=(--exclude '*')
  echo "맞출 폴더 (Pi 에 있는 것만): ${PIDIRS[*]}"
fi
EXCL+=("${ONLY[@]}")

busy() {   # bringup·loc tmux, ros2 launch 가 있으면 0
  "${RUN[@]}" 'tmux ls 2>/dev/null | grep -E "^(bringup|loc)[:]" && exit 0; pgrep -af "[r]os2 launch" && exit 0; exit 1'
}
pkg_of() { awk -F/ '{print ($2=="" ? "(맨위파일)" : $1)}'; }

case $mode in
  preview)
    echo "== Pi src 판 기록"
    "${RUN[@]}" "cd $WS/src && for f in .from_commit*; do [ -f \"\$f\" ] && echo \"  \$f: \$(head -c 200 \"\$f\")\"; done; for f in */.from_commit; do [ -f \"\$f\" ] && echo \"  \$f: \$(head -c 80 \"\$f\")\"; done; true"
    echo "== 바뀔 파일 (새 판 $C 기준, -c 내용 비교)"
    "${RS[@]}" -rlpcni "${EXCL[@]}" "$SRC/" "$DEST" > "$D/logs/pi_sync_changes_$C.txt"
    grep -E '^[<>c][fL]' "$D/logs/pi_sync_changes_$C.txt" | grep -E '^.[fL](\+|c|.s)' | awk '{print $2}' > "$D/logs/pi_sync_files_$C.txt"
    n=$(wc -l < "$D/logs/pi_sync_files_$C.txt")
    echo "  내용이 바뀌거나 새로 생기는 파일 $n 개 (권한만 바뀌는 것은 뺌). 패키지별:"
    pkg_of < "$D/logs/pi_sync_files_$C.txt" | sort | uniq -c | sort -rn | sed 's/^/   /'
    echo "  전체 목록: $D/logs/pi_sync_files_$C.txt"
    echo "== Pi 에만 있는 파일 (지우지 않음, 참고)"
    "${RS[@]}" -rlpcn --delete -i "${EXCL[@]}" "$SRC/" "$DEST" | grep '^\*deleting' | awk '{print $2}' > "$D/logs/pi_only_$C.txt"
    echo "  $(wc -l < "$D/logs/pi_only_$C.txt") 개. 패키지별:"; pkg_of < "$D/logs/pi_only_$C.txt" | sort | uniq -c | sort -rn | head -15 | sed 's/^/   /'
    echo "== 바뀌는 패키지의 Pi 빌드 여부 (COLCON_IGNORE·install)"
    pkg_of < "$D/logs/pi_sync_files_$C.txt" | sort -u > "$D/logs/pi_sync_pkgs_$C.txt"
    while read -r p; do
      [ -f "$SRC/$p/package.xml" ] || { echo "   $p: 패키지 아님"; continue; }
      st=$("${RUN[@]}" "cd $WS || exit; [ -e src/$p/COLCON_IGNORE ] && echo 'Pi에 COLCON_IGNORE'; [ -d install/$p ] && echo 'install 있음' || echo 'install 없음'" | tr '\n' ' ')
      ign=$([ -e "$SRC/$p/COLCON_IGNORE" ] && echo "(새 판에 COLCON_IGNORE)")
      echo "   $p: $st $ign"
    done < "$D/logs/pi_sync_pkgs_$C.txt"
    ;;
  run)
    if busy; then echo "**bringup·loc 또는 ros2 launch 가 떠 있음: 멈춤** (tmux 안에서 Ctrl+C 로 끈 뒤 다시)"; exit 10; fi
    ts=$(date +%Y%m%d_%H%M)
    echo "== 백업: $WS/../LogiCat_src_bak_$ts.tar.gz"
    "${RUN[@]}" "cd $WS && tar czf ../LogiCat_src_bak_$ts.tar.gz src && ls -l ../LogiCat_src_bak_$ts.tar.gz" || { echo "**백업 실패: 멈춤**"; exit 11; }
    echo "== rsync (지우기 없음)"
    "${RS[@]}" -rlpc --itemize-changes "${EXCL[@]}" "$SRC/" "$DEST" | grep -E '^.[fL](\+|c|.s)' | wc -l | sed 's/^/  바뀐 파일 수: /'
    subj=$(git -C "$REPO" log -1 --format=%s "${C%%+*}" | tr -cd '[:alnum:] #._/:()-')
    stamp="$C $subj (pi_sync $(date '+%F %T'))"
    "${RUN[@]}" "echo '$stamp' > $WS/src/.from_commit_sync; cat $WS/src/.from_commit_sync"
    echo "== 다시 비교 (0 이어야 함)"
    "${RS[@]}" -rlcni "${EXCL[@]}" "$SRC/" "$DEST" | grep -cE '^.[fL](\+|c|.s)'
    echo "되돌리기: Pi 에서 cd ~/LogiCat && rm -rf src && tar xzf ../LogiCat_src_bak_$ts.tar.gz"
    ;;
  build)
    [ $# -gt 0 ] || { echo "사용: $0 build PKG..."; exit 2; }
    if busy; then echo "**bringup·loc 또는 ros2 launch 가 떠 있음: 멈춤**"; exit 10; fi
    "${RUN[@]}" "cd $WS && source /opt/ros/lyrical/setup.bash >/dev/null && \
      sym=; find install -maxdepth 5 -path '*/share/*' -type l 2>/dev/null | head -1 | grep -q . && sym=--symlink-install; \
      echo \"colcon build \$sym --packages-select $*\"; \
      MAKEFLAGS=-j${JOBS:-1} colcon build \$sym --parallel-workers 1 --packages-select $* 2>&1 | tail -25; exit \${PIPESTATUS[0]}"
    echo "build rc=$?"
    ;;
  *) echo "사용: $0 preview|run|build PKG..."; exit 2 ;;
esac

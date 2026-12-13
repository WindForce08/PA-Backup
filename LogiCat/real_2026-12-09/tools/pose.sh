#!/bin/bash
# ArmGoal POSE drive 1회 (control_master 경로). 바퀴 명령 없음.
cd ~/GIT/LogiCat; source ~/GIT/LogiCat/real_2026-12-09/s1/env.bash >/dev/null 2>&1
S=$(dirname "$0"); ID=${ID:-7001}; POSE=${POSE:-drive}; WAIT=${WAIT:-5}
js() { timeout 6 ros2 topic echo --once /joint_states 2>/dev/null | awk '/^position:/{f=1;next} f&&/^- /{printf "%s ", $2; n++} n==6{exit}'; echo; }
echo "[$(date +%T)] 전 관절(gL gR j1 j2 j3 j4): $(js)"
timeout $((WAIT+7)) ros2 topic echo /arm/status > $S/arm_status_$ID.txt 2>&1 &
EP=$!; sleep 2
timeout 10 ros2 topic pub --once -w 1 /arm/goal logicat_interfaces/msg/ArmGoal \
  "{id: $ID, mode: 0, pose_name: $POSE, joint1: .nan}" > $S/pub_$ID.txt 2>&1
echo "[$(date +%T)] $POSE 보냄 rc=$?"; sleep $WAIT
echo "[$(date +%T)] 후 관절(gL gR j1 j2 j3 j4): $(js)"
wait $EP 2>/dev/null
echo "--- /arm/status (id $ID)"; python3 - $S/arm_status_$ID.txt $ID <<'PY'
import sys,re
txt=open(sys.argv[1]).read().split('---')
seen=[]
for b in txt:
    m=re.search(r'^id: (\d+)',b,re.M)
    if not m or m.group(1)!=sys.argv[2]: continue
    st=re.search(r'^state: (\d+)',b,re.M).group(1); ph=re.search(r'^phase: (.*)$',b,re.M).group(1)
    fc=re.search(r'code: (\S+)',b); seen.append((st,ph,fc.group(1) if fc else ''))
names={'0':'RUNNING','1':'SUCCEEDED','2':'FAILED','3':'CANCELED'}
out=[]
for s in seen:
    t=f"{names.get(s[0],s[0])}/{s[1]}"+(f"/fault {s[2]}" if s[2] not in ('','0',"''") else '')
    if not out or out[-1]!=t: out.append(t)
print(' → '.join(out) or '(없음)')
PY
echo "--- /hw/state"; timeout 6 ros2 topic echo --once /hw/state 2>&1 | command grep -E '^state|faults|warnings' -A1 | head -6

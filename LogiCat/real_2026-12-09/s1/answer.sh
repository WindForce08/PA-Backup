#!/usr/bin/env bash
# H0: 수동 서버(manual_executor.py, run.sh로 띄우면 키보드가 없음)에 답한다. 대시보드 "수동 집기·놓기" 카드 버튼과 같다.
# 사용: answer.sh            지금 기다리는 질문만 보여 줌
#       answer.sh ok|f|c|x   ok = 성공, f = 실패(집기 F21 / 놓기 F31), c = 불가(F20 / F30), x = 모듈 오류(F90)
# 형식: /manual_executor/prompt(latched JSON {id, kind, text, since}), /manual_executor/answer {"id", "key"}
source /home/pa31/GIT/LogiCat/real_2026-12-09/s1/env.bash >/dev/null || exit 1
key=${1:-}
prompt=$(timeout 8 ros2 topic echo --once --qos-durability transient_local /manual_executor/prompt std_msgs/msg/String \
         --field data 2>/dev/null | head -1)
id=$(python3 -c 'import json,sys
s = sys.argv[1].strip()
s = s[1:-1] if len(s) > 1 and s[0] == s[-1] and s[0] in "\x27\"" else s
try:
    d = json.loads(s)
except ValueError:
    d = {}
print(d.get("id", ""))
print(d.get("text", ""), file=sys.stderr)' "$prompt")
if [[ -z $id ]]; then echo "기다리는 질문 없음 (prompt: ${prompt:-못 받음})"; exit 1; fi
echo "질문 id $id"
[[ -z $key ]] && exit 0
case $key in ok|f|c|x) ;; *) echo "답은 ok, f, c, x 중 하나"; exit 1 ;; esac
ros2 topic pub -t 3 -r 5 -w 1 --max-wait-time-secs 3 /manual_executor/answer std_msgs/msg/String \
  "{data: '{\"id\": \"$id\", \"key\": \"$key\"}'}" >/dev/null && echo "답 보냄: $key"

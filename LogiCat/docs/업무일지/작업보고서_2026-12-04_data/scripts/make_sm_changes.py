#!/usr/bin/env python3
"""Build docs/state-machine-changes.html: plan vs current state machine, tables + graphviz SVG charts."""
import re
import subprocess
import sys
from pathlib import Path

OUT = Path(sys.argv[1])
FONT = "NanumGothic"
FONT_CSS = "NanumGothic, 'Noto Sans CJK KR', 'Malgun Gothic', 'Apple SD Gothic Neo', sans-serif"

BLUE, GRAY, RED, GREEN, AMBER = "#1458a6", "#7b8794", "#a22b32", "#176b50", "#b07400"
F_SAME, F_ADD, F_CHG, F_FAULT, F_NONE = "#eaf2fb", "#e3f4ec", "#fff4dc", "#fdecec", "#ffffff"

COMMON = f'''
  fontname="{FONT}"; bgcolor="transparent";
  node [fontname="{FONT}", fontsize=12, shape=box, style="rounded,filled", color="#5b6b7b", penwidth=1.2];
  edge [fontname="{FONT}", fontsize=10, color="{BLUE}", fontcolor="#24313d", penwidth=1.4, arrowsize=0.7];
'''


def svg(dot_src):
    out = subprocess.run(["dot", "-Tsvg"], input=dot_src.encode(), capture_output=True, check=True).stdout.decode()
    out = out[out.index("<svg"):]
    out = re.sub(r"<!--.*?-->\s*", "", out, flags=re.S)
    m = re.search(r'<svg width="([\d.]+)pt" height="([\d.]+)pt"', out)
    w = float(m.group(1))
    out = re.sub(r'<svg width="[\d.]+pt" height="[\d.]+pt"',
                 f'<svg role="img" style="width:100%;max-width:{w:.0f}pt;height:auto"', out, count=1)
    out = out.replace(f'font-family="{FONT}"', f'font-family="{FONT_CSS}"')
    return out


# ---- chart 1: state mapping ---------------------------------------------------------------------------------
chart_map = svg(f'''digraph G {{ {COMMON}
  rankdir=LR; nodesep=0.18; ranksep=1.5; newrank=true;
  node [width=2.1, height=0.42];
  subgraph cluster_plan {{ label="기존 계획 (화이트보드, 12-03)"; style="rounded"; color="#c9d3dc"; fontsize=13;
    p_hw [label="상위 SM\\nIDLE · RUN · FAULT", fillcolor="{F_SAME}"];
    p_n1 [label="(없음)", style="rounded,dashed", fillcolor="{F_NONE}", fontcolor="#8a96a3"];
    p_se [label="Search", fillcolor="{F_SAME}"];
    p_pp [label="Path planning", fillcolor="{F_SAME}"];
    p_pt [label="Path tracking", fillcolor="{F_SAME}"];
    p_pk [label="Pick", fillcolor="{F_SAME}"];
    p_pl [label="Place", fillcolor="{F_SAME}"];
    p_fa [label="FAULT", fillcolor="{F_SAME}"];
    p_n2 [label="(없음)", style="rounded,dashed", fillcolor="{F_NONE}", fontcolor="#8a96a3"];
  }}
  subgraph cluster_now {{ label="현재 구현 (logicat_mission, 12-04)"; style="rounded"; color="#c9d3dc"; fontsize=13;
    n_hw [label="상위 SM\\nIDLE · RUN · FAULT", fillcolor="{F_SAME}"];
    n_wa [label="WAIT", fillcolor="{F_ADD}", color="{GREEN}"];
    n_se [label="SEARCH", fillcolor="{F_CHG}", color="{AMBER}"];
    n_pp [label="PATH_PLANNING", fillcolor="{F_CHG}", color="{AMBER}"];
    n_pt [label="PATH_TRACKING", fillcolor="{F_CHG}", color="{AMBER}"];
    n_pk [label="PICK", fillcolor="{F_CHG}", color="{AMBER}"];
    n_pl [label="PLACE", fillcolor="{F_CHG}", color="{AMBER}"];
    n_fa [label="FAULT", fillcolor="{F_CHG}", color="{AMBER}"];
    n_do [label="DONE", fillcolor="{F_ADD}", color="{GREEN}"];
  }}
  node [shape=note, style="filled", fillcolor="#f7f9fb", color="#c9d3dc", fontsize=10, width=2.6, height=0.3];
  x_hw [label="감시 7종, 래치, /hw/start · stop · reset 추가"];
  x_wa [label="상위 RUN을 기다림. RUN 이탈 시 여기로 (G1)"];
  x_se [label="미션의 첫 상태로 옮김 (계획: 경로 추종 뒤)"];
  x_pp [label="task 4종: viewpoint · object · bin · retreat"];
  x_pt [label="mode: normal · approach · retreat\\n후진(Nav2 BackUp)도 여기서"];
  x_pk [label="다시 관측 → 검사 → ExecutePick → 그리퍼 확인"];
  x_pl [label="그리퍼 · 종류 확인 → ExecutePlace"];
  x_fa [label="스스로 복구 후 미션 복귀 (R1)\\n못 하면 상위 FAULT (R2–R4 → H5)"];
  x_do [label="목표 3개 또는 탐색 지점 소진. /mission/reset만 받음"];
  {{rank=same; p_hw; p_n1; p_se; p_pp; p_pt; p_pk; p_pl; p_fa; p_n2}}
  {{rank=same; n_hw; n_wa; n_se; n_pp; n_pt; n_pk; n_pl; n_fa; n_do}}
  p_n2 -> p_fa -> p_pl -> p_pk -> p_pt -> p_pp -> p_se -> p_n1 -> p_hw [style=invis];
  n_do -> n_fa -> n_pl -> n_pk -> n_pt -> n_pp -> n_se -> n_wa -> n_hw [style=invis];
  p_hw -> n_hw [label="같음", color="{GRAY}"];
  p_n1 -> n_wa [label="추가", color="{GREEN}", fontcolor="{GREEN}"];
  p_se -> n_se [label="순서 변경", color="{AMBER}", fontcolor="{AMBER}"];
  p_pp -> n_pp [label="task 추가", color="{AMBER}", fontcolor="{AMBER}"];
  p_pt -> n_pt [label="모드 · 후진 추가", color="{AMBER}", fontcolor="{AMBER}"];
  p_pk -> n_pk [label="단계 구체화", color="{AMBER}", fontcolor="{AMBER}"];
  p_pl -> n_pl [label="단계 구체화", color="{AMBER}", fontcolor="{AMBER}"];
  p_fa -> n_fa [label="복구 추가", color="{AMBER}", fontcolor="{AMBER}"];
  p_n2 -> n_do [label="추가", color="{GREEN}", fontcolor="{GREEN}"];
  edge [arrowhead=none, style=dotted, color="#9aa7b4"];
  n_hw -> x_hw; n_wa -> x_wa; n_se -> x_se; n_pp -> x_pp; n_pt -> x_pt; n_pk -> x_pk; n_pl -> x_pl; n_fa -> x_fa; n_do -> x_do;
}}''')

# ---- chart 2: mission order ---------------------------------------------------------------------------------
chart_order = svg(f'''digraph G {{ {COMMON}
  rankdir=TB; nodesep=0.9; ranksep=0.32; newrank=true;
  node [width=2.3, height=0.46];
  subgraph cluster_plan {{ label="기존 계획 (화이트보드 설명 순서)"; style="rounded"; color="#c9d3dc"; fontsize=13;
    a1 [label="Path planning", fillcolor="{F_SAME}"];
    a2 [label="Path tracking", fillcolor="{F_SAME}"];
    a3 [label="Search", fillcolor="{F_SAME}"];
    a4 [label="Pick", fillcolor="{F_SAME}"];
    a5 [label="Place", fillcolor="{F_SAME}"];
    a1 -> a2 -> a3 -> a4 -> a5 [color="{GRAY}"];
  }}
  subgraph cluster_now {{ label="현재 구현 (물체 1개)"; style="rounded"; color="#c9d3dc"; fontsize=13;
    b0 [label="WAIT", fillcolor="{F_ADD}", color="{GREEN}"];
    b1 [label="SEARCH\\n팔 회전 스캔", fillcolor="{F_CHG}", color="{AMBER}"];
    b2 [label="PATH_PLANNING\\ntask OBJECT", fillcolor="{F_SAME}"];
    b3 [label="PATH_TRACKING\\nNORMAL → APPROACH", fillcolor="{F_SAME}"];
    b4 [label="PICK", fillcolor="{F_SAME}"];
    b5 [label="PATH_TRACKING\\ntask RETREAT · 후진 0.20 m", fillcolor="{F_ADD}", color="{GREEN}"];
    b6 [label="PATH_PLANNING\\ntask BIN", fillcolor="{F_ADD}", color="{GREEN}"];
    b7 [label="PATH_TRACKING\\nNORMAL → APPROACH", fillcolor="{F_ADD}", color="{GREEN}"];
    b8 [label="PLACE", fillcolor="{F_SAME}"];
    b9 [label="PATH_TRACKING\\ntask RETREAT · 후진 0.20 m", fillcolor="{F_ADD}", color="{GREEN}"];
    b10 [label="DONE", fillcolor="{F_ADD}", color="{GREEN}"];
    b0 -> b1 [label=" W3"]; b1 -> b2 [label=" S1"]; b2 -> b3 [label=" P1"]; b3 -> b4 [label=" K2"];
    b4 -> b5 [label=" C7"]; b5 -> b6 [label=" K5"]; b6 -> b7 [label=" P1"]; b7 -> b8 [label=" K3"];
    b8 -> b9 [label=" L3 · L4"]; b9 -> b10 [label=" K5 3개 다 넣음"];
    b9 -> b2 [label="K5 찾아 둔 물체 있음", constraint=false, style=dashed];
    b9 -> b1 [label="K5 없음", constraint=false, style=dashed];
  }}
  {{rank=same; a1; b1}}
}}''')

# ---- chart 3: current mission state machine, split in two --------------------------------------------------
chart_mission = svg(f'''digraph G {{ {COMMON}
  rankdir=TB; nodesep=0.6; ranksep=0.6;
  node [width=1.8, height=0.5, fontsize=14];
  edge [fontsize=12];
  WAIT [fillcolor="{F_ADD}", color="{GREEN}"];
  SEARCH [fillcolor="{F_SAME}"];
  DONE [fillcolor="{F_ADD}", color="{GREEN}"];
  PATH_PLANNING [fillcolor="{F_SAME}"];
  PATH_TRACKING [fillcolor="{F_SAME}"];
  PICK [fillcolor="{F_SAME}"];
  PLACE [fillcolor="{F_SAME}"];
  {{rank=same; SEARCH; DONE}}
  {{rank=same; PICK; PLACE}}
  WAIT -> SEARCH [label=" W3 시작"];
  WAIT -> PATH_PLANNING [label=" W2 든 채 재개"];
  WAIT -> DONE [label=" W1"];
  SEARCH -> PATH_PLANNING [label=" S1 · S2 · S3 · S5"];
  SEARCH -> DONE [label=" S6 지점 소진"];
  PATH_PLANNING -> PATH_TRACKING [label=" P1 경로 있음"];
  PATH_TRACKING -> PICK [label=" K2"];
  PATH_TRACKING -> PLACE [label=" K3"];
  PICK -> PATH_TRACKING [label=" C7 집음 → 후진"];
  PLACE -> PATH_TRACKING [label=" L3 · L4 넣음 → 후진"];
  PATH_TRACKING -> PATH_PLANNING [label=" K5 후진 끝"];
  PATH_TRACKING -> SEARCH [label=" K1 · K4 · K5"];
  PATH_TRACKING -> DONE [label=" K5 3개 끝"];
  edge [color="{GRAY}", style=dashed, fontcolor="#4b5866"];
  PATH_PLANNING -> PATH_PLANNING [label=" P2 · P6 · P7"];
  PATH_PLANNING -> SEARCH [label=" P3"];
  PATH_PLANNING -> DONE [label=" P4"];
  PATH_TRACKING -> PATH_PLANNING [label=" K6–K8 재계획"];
  PICK -> PICK [label=" C8 빈손"];
  PICK -> PATH_PLANNING [label=" C1 · C4 · C6"];
  PICK -> SEARCH [label=" C3 · C9"];
  PLACE -> SEARCH [label=" L1 · L5"];
}}''')

chart_fault = svg(f'''digraph G {{ {COMMON}
  rankdir=LR; nodesep=0.3; ranksep=1.1;
  node [width=1.8, height=0.46, fontsize=14, fillcolor="{F_SAME}"];
  edge [fontsize=12];
  subgraph cluster_src {{ label="FAULT로 가는 곳"; style="rounded"; color="#c9d3dc"; fontsize=13;
    s_se [label="SEARCH"]; s_pp [label="PATH_PLANNING"]; s_pt [label="PATH_TRACKING"]; s_pk [label="PICK"]; s_pl [label="PLACE"];
  }}
  FAULT [fillcolor="{F_FAULT}", color="{RED}", label="FAULT\\n요청 취소 · 정지 · 팔 자세 복구", width=2.6, height=0.8];
  subgraph cluster_dst {{ label="복구 뒤"; style="rounded"; color="#c9d3dc"; fontsize=13;
    d_se [label="SEARCH (제자리)"]; d_pp [label="PATH_PLANNING\\n재활용함으로"];
    d_up [label="상위 SM FAULT (H5)\\n바퀴 컨트롤러 끔", fillcolor="{F_FAULT}", color="{RED}"];
  }}
  d_wait [label="하위 SM WAIT\\ncontext 유지", fillcolor="{F_ADD}", color="{GREEN}"];
  edge [color="{RED}", style=dashed, fontcolor="{RED}"];
  s_se -> FAULT [label="S7–S10"];
  s_pp -> FAULT [label="P5 · P8 · G2"];
  s_pt -> FAULT [label="K9 · K11 · G2"];
  s_pk -> FAULT [label="C10–C12"];
  s_pl -> FAULT [label="L2 · L6–L9"];
  FAULT -> d_up [label="R2–R4 복구 불가\\nrecoverable = false"];
  d_up -> d_wait [label="G1", color="#586777", fontcolor="#586777", style=dotted];
  edge [color="{GREEN}", style=solid, fontcolor="{GREEN}"];
  FAULT -> d_se [label="R1 빈손"];
  FAULT -> d_pp [label="R1 든 채"];
}}''')

# ---- chart 4: hardware state machine ------------------------------------------------------------------------
chart_hw = svg(f'''digraph G {{ {COMMON}
  rankdir=LR; nodesep=0.8; ranksep=1.4;
  node [width=1.3, height=0.5, fontsize=13, fillcolor="{F_SAME}"];
  start [shape=point, width=0.12, style=filled, fillcolor="#24313d"];
  FAULT [fillcolor="{F_FAULT}", color="{RED}"];
  start -> IDLE;
  IDLE -> RUN [label=" H1 /hw/start, 감시 정상"];
  RUN -> IDLE [label=" H3 /hw/stop"];
  IDLE -> IDLE [label=" H2 시작 거부", color="{GRAY}", style=dashed];
  IDLE -> FAULT [label=" H4 감시 위반", color="{RED}", fontcolor="{RED}", style=dashed];
  RUN -> FAULT [label=" H4 감시 위반\\n H5 미션 복구 불가", color="{RED}", fontcolor="{RED}", style=dashed];
  FAULT -> IDLE [label=" H6 /hw/reset, 감시 정상", color="{GREEN}", fontcolor="{GREEN}"];
  FAULT -> FAULT [label=" H7 리셋 거부", color="{GRAY}", style=dashed];
}}''')

# ---- tables -------------------------------------------------------------------------------------------------
TAG = {"유지": "same", "변경": "chg", "추가": "add", "주의": "warn", "기록 없음": "warn", "추정": "chg", "미정": "same"}


def tag(t):
    return f'<span class="tag {TAG[t]}">{t}</span>'


def table(head, rows, cls=""):
    h = "".join(f"<th>{c}</th>" for c in head)
    b = "\n".join("<tr>" + "".join(f"<td>{c}</td>" for c in r) + "</tr>" for r in rows)
    return f'<div class="table-wrap"><table class="{cls}"><thead><tr>{h}</tr></thead><tbody>\n{b}\n</tbody></table></div>'


changes = table(
    ["항목", "기존 계획 (화이트보드)", "기존 전이표 HTML (12-03)", "현재 코드", "구분"],
    [
        ["상위 상태", "IDLE · RUN · FAULT", "같음, 전이 H1–H7", "같음. 감시 7종, FAULT 래치", tag("유지")],
        ["하위 상태", "6개: Path planning, Path tracking, Pick, Place, Search, FAULT",
         "8개: WAIT · DONE 추가", "8개 (HTML과 같음)", tag("추가")],
        ["미션 순서", "경로 계획 → 경로 추종 → Search → Pick → Place", "SEARCH부터 시작",
         "SEARCH → 경로 → PICK → <b>후진</b> → 경로 → PLACE → <b>후진</b>", tag("변경")],
        ["주행 목적 (task)", "없음", "SEARCH_VIEWPOINT · OBJECT · BIN · RETREAT",
         "같음. 도착 뒤 다음 상태를 task로 정함", tag("추가")],
        ["후진 경로", "path_planner의 \"후진경로\"", "RETREAT는 PATH_PLANNING을 거치지 않음",
         "PATH_TRACKING에서 Nav2 <code>BackUp</code> 0.20 m, 0.05 m/s", tag("변경")],
        ["주행 모드", "\"controller에 state 전달\"", "NORMAL → APPROACH, 후진은 BackUp",
         "NORMAL · APPROACH · RETREAT. 상태가 아니라 <code>FollowPath</code>의 controller_id", tag("변경")],
        ["FAULT 역할", "하위 FAULT, H 코드는 상위로", "하위가 복구(R1), 못 하면 상위로(R2–R4 → H5)",
         "같음. 미션 중 고장 3회까지 복구", tag("변경")],
        ["실패 처리", "F 코드는 재시도하거나 상위로", "대부분 FAULT를 거치지 않고 다른 전이",
         "같음 (아래 FAULT 코드 표)", tag("변경")],
        ["FAULT 코드", "13개: H01–H04, F10–F41", "H05 · H06 · H07 · F12 · F90 추가", "18개", tag("추가")],
        ["전이 규칙", "화살표 수준", "하위 59행 + 상위 7행", "하위 <b>60행</b>(S10 추가) + 상위 7행. 단위 시험 58개",
         tag("추가")],
        ["모듈", "5개: path_planner, path_tracker, pick, place, search", "–",
         "10개: + target_planner, robot_state, action_call, arm_motion, floor_geometry", tag("추가")],
        ["하위 SM 위치", "하위 SM ↔ Planning Master가 state·보고를 주고받음", "–",
         "<code>planning_master</code> 노드 안의 <code>MissionStateMachine</code>(ROS 없는 순수 로직)", tag("변경")],
        ["Search", "arm 회전 × N", "–", "joint1 −60 · −30 · 0 · 30 · 60°, 다시 보기는 −15 · 0 · 15°, 탐색 지점 이동",
         tag("변경")],
        ["Pick", "잡기 가능 검사 → 잡기", "–",
         "정지 대기 → 다시 관측 → 검사 → <code>ExecutePick</code> → 그리퍼 확인 → 운반 자세", tag("변경")],
        ["Place", "놓기 가능 검사 → 놓기", "–", "그리퍼 확인 → 재활용함 종류 확인 → <code>ExecutePlace</code> → 주행 자세",
         tag("변경")],
        ["상태 줄", "SEARCH · PICK · PLACE · FAULT 예", "–", "8개 상태 모두, 끝에 <code>placed</code>. PICK의 target, FAULT의 object 없음",
         tag("변경")],
    ])

states = table(
    ["상태", "기존 계획", "들어갈 때 하는 일 (현재)", "끝나면 (주요 전이)"],
    [
        ["<b>WAIT</b>", tag("추가") + " 없음", "없음. 상위 RUN을 기다림",
         "SEARCH(W3). 든 채면 PATH_PLANNING(W2). 이미 다 넣었으면 DONE(W1)"],
        ["<b>SEARCH</b>", "Search", "팔 관측 자세 → joint1 5단계마다 <code>Detect</code> → <code>map</code>에 등록 → 주행 자세",
         "물체 있음 → PATH_PLANNING(S1). 없음 → 다음 탐색 지점(S5) 또는 DONE(S6). 카메라 자세 실패 → FAULT(S7)"],
        ["<b>PATH_PLANNING</b>", "Path planning",
         "(<code>unstick</code>이면 먼저 Spin) → Nav2 <code>ComputePathToPose</code> → 경로 위 footprint 검사",
         "PATH_TRACKING(P1). 실패하면 접근 방향을 바꿔 다시(P2). 3방향 다 실패: 물체·탐색 지점은 건너뜀(P3·P4), 재활용함은 FAULT(P5)"],
        ["<b>PATH_TRACKING</b>", "Path tracking",
         "<code>FollowPath</code> NORMAL → 남은 0.30 m부터 APPROACH. RETREAT면 <code>BackUp</code> 0.20 m. 막힘 감시",
         "task로 갈림: PICK(K2), PLACE(K3), SEARCH(K1·K4), 후진 끝(K5). 막힘은 재계획 2회(K6–K8), 그 뒤 FAULT(K9)"],
        ["<b>PICK</b>", "Pick", "정지 대기 → 다시 관측 → 집기 가능 검사 → <code>ExecutePick</code> → 그리퍼 확인 → 운반 자세",
         "집음 → 후진(C7). 빈손 → 다시 집기 3회(C8). 닿지 않음 → 재접근(C1). 잡기 불가 → 다른 방향(C4)"],
        ["<b>PLACE</b>", "Place", "그리퍼 확인 → 재활용함 종류 확인 → <code>ExecutePlace</code> → 주행 자세",
         "넣음 → 후진(L3·L4). 밖으로 떨어짐 → SEARCH(L5)"],
        ["<b>FAULT</b>", "FAULT", "요청 모두 취소, 차체 정지, 팔을 운반 자세(든 채) 또는 주행 자세로",
         "복구되면 SEARCH 또는 재활용함으로 PATH_PLANNING(R1). 못 하면 머물고 상위 FAULT로(R2–R4 → H5)"],
        ["<b>DONE</b>", tag("추가") + " 없음", "팔 주행 자세, 결과 보고", "<code>/mission/reset</code>(G3)만 받음"],
    ])

S = ["WAIT", "SEARCH", "PATH_PLANNING", "PATH_TRACKING", "PICK", "PLACE", "FAULT", "DONE"]
M = {
    "WAIT": {"WAIT": "G3", "SEARCH": "W2 · W3", "PATH_PLANNING": "W2", "DONE": "W1"},
    "SEARCH": {"WAIT": "G1 · G3", "PATH_PLANNING": "S1–S5", "FAULT": "S7–S10", "DONE": "S4 · S6"},
    "PATH_PLANNING": {"WAIT": "G1 · G3", "SEARCH": "P3 · P7", "PATH_PLANNING": "P2–P4 · P6 · P7",
                      "PATH_TRACKING": "P1", "FAULT": "G2 · P5 · P7 · P8", "DONE": "P4 · P7"},
    "PATH_TRACKING": {"WAIT": "G1 · G3", "SEARCH": "K1 · K4 · K5 · K10", "PATH_PLANNING": "K5–K8 · K10",
                      "PICK": "K2", "PLACE": "K3", "FAULT": "G2 · K9 · K11", "DONE": "K5 · K10"},
    "PICK": {"WAIT": "G1 · G3", "SEARCH": "C2 · C3 · C5 · C6 · C9", "PATH_PLANNING": "C1 · C2 · C4–C6",
             "PATH_TRACKING": "C7", "PICK": "C8", "FAULT": "C10–C12"},
    "PLACE": {"WAIT": "G1 · G3", "SEARCH": "L1 · L5", "PATH_TRACKING": "L3 · L4", "FAULT": "L2 · L6–L9"},
    "FAULT": {"WAIT": "G1 · G3", "SEARCH": "R1", "PATH_PLANNING": "R1", "FAULT": "R2–R4 (머묾)"},
    "DONE": {"WAIT": "G3"},
}


def cell(frm, to):
    v = M[frm].get(to, "")
    if not v:
        return '<td class="mx empty"></td>'
    kind = "fault" if to == "FAULT" else "global" if to == "WAIT" else "self" if frm == to else "go"
    return f'<td class="mx {kind}">{v}</td>'


short = {"PATH_PLANNING": "PATH_<br>PLANNING", "PATH_TRACKING": "PATH_<br>TRACKING"}
matrix = ('<div class="table-wrap"><table class="matrix"><thead><tr><th>지금 상태 ↓ / 다음 상태 →</th>'
          + "".join(f"<th>{short.get(s, s)}</th>" for s in S) + "</tr></thead><tbody>\n"
          + "\n".join(f"<tr><th>{s}</th>" + "".join(cell(s, t) for t in S) + "</tr>" for s in S)
          + "\n</tbody></table></div>")

faults = table(
    ["코드", "의미", "기존 계획", "현재 처리 (행)", "FAULT 상태로 가나"],
    [
        ["H01", "모터 무응답", "상위 FAULT", "실행기 결과로 오면 하위 FAULT → 복구 안 함 → 상위 FAULT (C10·L7 → R2 → H5). 상위 SM이 직접 감지하지는 않음", "예"],
        ["H02", "모터 과부하·과열", "상위 FAULT", "H01과 같음", "예"],
        ["H03", "카메라 프레임 끊김", "상위 FAULT", "상위 SM 감시(지금 <code>camera.enabled: false</code>). <code>Detect</code> 결과로 오면 S10", "예"],
        ["H04", "배터리 낮음", "상위 FAULT", "상위 SM 감시 (10 s 중앙값 &lt; 11.0 V)", "예"],
        ["H05 " + tag("추가"), "토픽 끊김, 컨트롤러 비활성", "–", "상위 SM 감시", "예"],
        ["H06 " + tag("추가"), "<code>map → odom</code> 오래됨, PC–Pi 시계 차", "–", "상위 SM 감시", "예"],
        ["H07 " + tag("추가"), "비상 정지 <code>/estop</code>", "–", "상위 SM 감시, 리셋까지 유지", "예"],
        ["F10", "물체 없음", "하위 처리", "다음 탐색 지점(S5). 없으면 DONE(S6)", "<b>아니오</b>"],
        ["F11", "종류 불확실", "하위 처리", "가까이 가서 다시 보기 2회(S3 → K1), 그 뒤 건너뜀(S4)", "<b>아니오</b>"],
        ["F12 " + tag("추가"), "카메라 자세를 못 구함", "–", "FAULT (S7, 시간 초과 S8)", "예"],
        ["F20", "잡기 불가", "하위 처리", "다른 방향에서 접근(C4). 3방향 뒤 건너뜀(C5)", "<b>아니오</b>"],
        ["F21", "잡기 실패 (빈손)", "3회까지 재시도", "다시 집기 3회(C8), 그 뒤 건너뛰고 SEARCH(C9)", "<b>아니오</b>"],
        ["F22", "운반 중 떨어뜨림", "하위 처리", "FAULT (G2, L6)", "예"],
        ["F30", "놓기 불가", "하위 처리", "설정 좌표 재활용함이면 FAULT 후 복구 안 함(L2 → R2). 검출한 재활용함이면 지우고 다시 찾기(L1)", "설정일 때만"],
        ["F31", "놓기 실패 (밖으로 떨어짐)", "하위 처리", "떨어진 물체를 새로 등록하고 SEARCH(L5)", "<b>아니오</b>"],
        ["F40", "경로 없음", "하위 처리", "물체·탐색 지점은 건너뜀(P3·P4). 재활용함만 FAULT(P5)", "재활용함만"],
        ["F41", "추종 실패·막힘", "하위 처리", "회전 빼내기 + 재계획 2회(K6–K8), 그 뒤 FAULT(K9)", "예"],
        ["F90 " + tag("추가"), "모듈 오류, 집기·놓기 시간 초과", "–", "재시도 없이 FAULT", "예"],
    ])

lines = table(
    ["상태", "기존 계획 (팀 초안)", "현재 코드가 내는 줄", "차이"],
    [
        ["WAIT", "–", "<code>State: WAIT | hw: IDLE | placed: 0/3</code>", tag("추가")],
        ["SEARCH", "<code>State: SEARCH | step: 3/8 | found: can, carton</code>",
         "<code>State: SEARCH | step: 3/5 | found: can, carton | placed: 0/3</code>", "단계 수 5(기본)"],
        ["PATH_PLANNING", "–", "<code>State: PATH_PLANNING | task: object | object: can | attempt: 1 | placed: 0/3</code>", tag("추가")],
        ["PATH_TRACKING", "–", "<code>State: PATH_TRACKING | task: bin | bin: plastic | mode: approach | placed: 1/3</code>",
         tag("추가") + " 상태 문장 실험의 APPROACH는 여기의 <code>mode</code>"],
        ["PICK", "<code>State: PICK | object: can | target: 0.24 m, left 12 deg | attempt: 1</code>",
         "<code>State: PICK | object: can | attempt: 1 | placed: 0/3</code>", tag("주의") + " <code>target</code>(거리·각도) 없음"],
        ["PLACE", "<code>State: PLACE | object: bottle | bin: plastic</code>",
         "<code>State: PLACE | object: bottle | bin: plastic | placed: 0/3</code>", "같음"],
        ["FAULT", "<code>State: FAULT | code: F21 | in: PICK | object: can</code>",
         "<code>State: FAULT | code: F41 | in: PATH_TRACKING | placed: 1/3</code>",
         tag("주의") + " <code>object</code> 없음. 복구 불가면 <code>| not recoverable</code>. F21은 이제 FAULT로 가지 않아 계획의 예는 안 나옴"],
        ["DONE", "–", "<code>State: DONE | placed: 3/3</code>", tag("추가")],
    ])

html_diff = table(
    ["행", "기존 전이표 HTML (12-03)", "현재 코드", "구분"],
    [
        ["S10", "없음", "search 결과에 H 코드(H03 카메라 끊김)가 오면 F90으로 바꾸지 않고 그 코드로 FAULT. 복구 안 함(R2)", tag("추가")],
        ["S9", "<code>search.error</code> → F90", "search가 예상 밖 코드를 내도 F90", tag("변경")],
        ["C4 · C5", "검사 단계의 CANNOT_GRASP만", "실행 단계에서 실행기가 F20을 내도 같은 처리", tag("변경")],
        ["C12", "<code>pick.error</code> → F90", "검사 실패인데 이유 없음, 실패인데 쓸 코드 없음(D4)도 F90", tag("변경")],
        ["L9", "<code>place.error</code> → F90", "실패인데 쓸 코드 없음도 F90", tag("변경")],
        ["L1 · L2", "BIN_NOT_SEEN 또는 CLASS_MISMATCH", "BIN_NOT_SEEN 검사는 아직 없음. 지금은 CLASS_MISMATCH만 옴", tag("주의")],
        ["G2", "PATH_PLANNING · PATH_TRACKING에서 <code>grip.lost</code>", "<code>holding</code>일 때만. 그리퍼가 0.5 s 넘게 닫힌 값이면 발생", tag("변경")],
        ["H4", "감시 위반 (H01–H06)", "상위 SM이 직접 보는 것은 H03(꺼짐) · H04 · H05 · H06 · <b>H07</b>. H01 · H02는 실행기 결과로만 옴", tag("변경")],
        ["H2 · H7", "하나라도 비정상이면 거부", "한 번도 데이터를 못 받은 항목(준비 안 됨)도 거부. 고장으로는 보지 않음", tag("변경")],
        ["FAULT 중 감시", "–", "바퀴 컨트롤러를 끄므로 <code>/odom</code>은 FAULT·리셋 검사에서 빼고, 리셋 때 타이머를 새로 시작", tag("추가")],
    ])

todo = table(
    ["항목", "지금", "영향"],
    [
        ["탐색 지점 (<code>viewpoints</code>)", "설정에 없음", "첫 SEARCH에서 못 찾으면 바로 DONE(S6)"],
        ["재활용함 좌표 (<code>bin_poses</code>)", "설정에 없음", "물체를 든 뒤 재활용함부터 찾으러 SEARCH로 감. 든 물체가 카메라를 가릴 수 있음"],
        ["운반 자세", "주행 자세와 같음 (미정)", "든 채 주행할 때 footprint가 맞는지 모름"],
        ["손목 카메라 감시 (H03)", "꺼짐", "실물에서 카메라를 쓰기 시작하면 켬"],
        ["모터 고장 (H01 · H02)", "상위 SM이 감지하지 않음", "실행기나 드라이버가 알려 줘야 함"],
        ["상태 줄 키", "위 표", "상태 문장 템플릿·학습 데이터를 만들기 전에 팀에서 확정 (PICK의 target 등)"],
        ["실물 시험", "mock 시험만 통과", "상위 SM 실물 시험(H1–H7), 주행 연결부터"],
    ])


NOREC, GUESS, UNDEC = tag("기록 없음"), tag("추정"), tag("미정")

reasons = table(
    ["항목", "왜 바꿨나", "근거"],
    [
        ["상위 상태", "상태는 그대로 두고 감시를 붙였습니다. 안전 판단은 Wi-Fi가 끊겨도 동작해야 해서 Pi에서 돌립니다. "
         "실제로 방전 때 OpenCR 통신이 끊긴 일, PC–Pi 시계가 0.19 s 틀어져 좌표 변환이 무너진 일이 있었습니다", "설계 1 · 2절"],
        ["하위 상태 (WAIT · DONE)", "전이를 단순하게 하려고 넣었습니다. "
         "<b>WAIT</b>는 상위 SM이 RUN이 될 때까지 기다리는 곳입니다. 멈췄다 다시 켜도 context를 지우지 않아 하던 일을 이어서 합니다. "
         "<b>DONE</b>은 끝나는 곳을 하나로 모읍니다. 상위 SM을 껐다 켜도 DONE에 남아 끝난 미션이 저절로 다시 시작하지 않습니다(D8)", "설계 3절, 9.1, D8"],
        ["미션 순서", "물체가 미로 바닥에 무작위로 놓여 있어 처음에는 위치를 모릅니다. 경로 계획에는 목표 자세가 필요하고, 목표 자세는 search가 찾은 물체 위치로 계산합니다. 그래서 찾기가 먼저입니다. "
         "후진은 집기·놓기 자세에서 물체가 몸 앞 3–10 cm에 있어서, 물체·벽 앞에서 빠져나와야 다음 경로를 잡을 수 있기 때문에 넣었습니다", "설계 머리말(미션), 4.1, 4.2"],
        ["주행 목적 (task)", "물체·재활용함·탐색 지점 어디로 가든 경로 계획과 추종은 같은 일입니다. 그래서 상태를 목적마다 늘리지 않고 같은 두 상태를 씁니다. 도착한 뒤 할 일만 task로 갈립니다", "설계 3절, 커밋 1444ad9"],
        ["후진 경로", "짧은 직선이라 경로 계산이 필요 없고, Nav2 <code>BackUp</code>에 충돌 검사가 들어 있습니다. LiDAR가 뒤쪽 ±19°를 못 봐서 비용 지도에 남은 정보로만 검사하므로 0.20 m, 0.05 m/s로 짧고 느리게 합니다", "설계 4.2, 9.4"],
        ["주행 모드", "팔이 닿으려면 물체가 바퀴축 앞 0.13–0.20 m(폭 7 cm)에 와야 합니다. Nav2 기본 도착 허용 0.25 m로는 맞출 수 없어서 마지막 0.30 m만 APPROACH(0.04 m/s, 0.02 m)로 갑니다. "
         "화이트보드의 \"controller에 state 전달\"은 Nav2에서 <code>FollowPath</code> 목표의 controller · goal checker · progress checker id로 하는 일이라 그 방식으로 구현했습니다", "설계 4.1, 4.3, 9.4"],
        ["FAULT 역할", "작은 실패로 미션 전체를 세우지 않으려고 하위 SM이 먼저 복구하고, 못 할 때만 상위로 올립니다. "
         "H 코드(하드웨어 원인)와 F30(설정한 재활용함 좌표가 틀림)은 미션 안에서 고칠 수 없어서 바로 올립니다. 고장 3회 한도의 근거는 " + NOREC, "설계 3절 표, 9.2.2 규칙 5, 10.4"],
        ["실패 처리", "한도를 넘어도 그 대상만 건너뛰고(UNREACHABLE로 표시) 이미 찾은 다른 물체나 SEARCH로 가서 미션을 계속합니다. 코드별 이유는 아래 세부 표에 있습니다", "설계 10.3"],
        ["FAULT 코드", "팀 코드표(H01–H04, F10–F41)에 없는 감시 항목과 실패를 나타내려고 더했습니다. "
         "H05 토픽 · 컨트롤러, H06 위치 추정 · 시계 차, H07 비상 정지, F12 바닥 평면 실패(41° 우회 방식에서 생기는 실패), F90 모듈 오류(D4)", "설계 7절, D4"],
        ["전이 규칙", "같은 이벤트라도 조건(가드)에 따라 갈 곳이 다르므로 \"이벤트 하나 + 가드\"로 행을 나눴습니다. 행 ID를 단위 시험 이름과 <code>/mission/events</code> 로그에 그대로 써서 코드 · 시험 · 실험 기록이 같은 이름을 씁니다. "
         "<b>S10</b>은 search 결과의 H 코드가 F90으로 바뀌어 복구 가능한 고장이 되던 것을 막으려고 추가했습니다", "설계 1 · 9절, 커밋 cd4a97a"],
        ["모듈", "<b>target_planner</b>: 다음 목표 선택과 접근 자세 계산(이 설계의 핵심), 목표가 아닌 물체를 장애물로 알림(LiDAR 높이 0.132 m에서는 안 보임). "
         "<b>floor_geometry</b>: 손목 카메라 41° 불일치 우회. <b>arm_motion</b>: 주행 · 관측 · 운반 자세. "
         "<b>action_call</b>: 결과 해석 규칙(9.2.2)을 모든 모듈이 똑같이 따르게. <b>robot_state</b>: 모듈이 같이 읽는 로봇 상태", "설계 4.1, 4.4, 커밋 a8681b5"],
        ["하위 SM 위치", "ROS를 쓰지 않는 순수 로직이라 전이표를 단위 시험으로 확인할 수 있습니다. 상위 SM과 같이 Pi의 한 실행 파일에서 돕니다. 모듈을 노드가 아니라 클래스로 둔 이유는 " + NOREC, "설계 1절"],
        ["Search", "관측 자세는 팀 손목 카메라 실험의 자세, 각도는 파라미터입니다. 시간 값은 검출 0.28 s + 분류 0.82 s(팀 실험)를 기준으로 정했습니다. "
         "카메라 높이 · 기울기는 바닥 평면에서 구합니다(41° 불일치). 다시 보기는 종류가 불확실한(F11) 물체를 가까이서 보려고 넣었습니다. "
         "탐색 지점을 옮겨 다니는 이유는 " + NOREC + " 한 자리에서 팔만 돌려서는 미로 전체를 볼 수 없어서로 보입니다 " + GUESS, "설계 4.1, 4.4, 9.4"],
        ["Pick", "집기 가능 검사(손 닿는 범위, 차체 정지, 빈 그리퍼, 재질 판정, 뎁스 유효)를 하려고 정지 대기와 다시 관측을 넣었습니다. "
         "실행기가 성공이라고 해도 그리퍼 위치로 한 번 더 확인합니다. 실행기는 SmolVLA와 IK를 같은 action으로 바꿔 끼우기로 정했습니다", "설계 4.5, 6절"],
        ["Place", "들고 있는지(그리퍼), 재활용함 재질과 물체 재질이 같은지 확인합니다. 재활용함을 다시 보는 검사는 든 물체가 카메라를 가릴 수 있어서 아직 하지 않습니다", "설계 4.6, 9.6"],
        ["상태 줄", "상태가 8개로 늘어 새 상태의 줄이 생겼습니다. 끝에 <code>placed</code>를 붙인 것, PICK의 <code>target</code>과 FAULT의 <code>object</code>를 뺀 것은 " + NOREC
         + " 설계 9.5에는 target · object가 있어서 구현에서 빠진 것으로 보입니다 " + GUESS, "설계 9.5, planning_master.cpp"],
    ], cls="reasons")

def group(title):
    return [f'<b class="grp">{title}</b>', "", ""]

details = table(
    ["결정", "이유", "근거"],
    [
        group("주행"),
        ["attempt · replans는 task가 바뀔 때만 0으로", "같은 task 안에서 재계획할 때 되돌리면 막힘과 재계획이 끝없이 반복됩니다", "설계 9.1"],
        ["경로 위 footprint 재검사 (<code>/is_path_valid</code>)", "NavFn은 로봇을 점으로 보고 계획합니다", "설계 4.2"],
        ["막힘 감지 (<code>/cmd_vel_nav</code> ≠ 0, <code>/cmd_vel</code> ≈ 0이 2 s)", "충돌 감시가 MPPI가 고른 방향을 계속 막는 교착입니다. 12-02 실물 녹화(loop7)에서 확인한 패턴입니다", "설계 4.3, 9.4"],
        ["진척 판정에 제자리 회전 포함", "좁은 곳에서 회전이 20 s를 넘겨 실패한 사례가 있습니다", "설계 4.3"],
        ["다른 바닥 물체를 장애물 점군으로 발행", "지금 목표가 아닌 물체는 LiDAR(높이 0.132 m)에 안 보여 밟을 수 있습니다", "설계 4.1"],
        ["목표 선택은 직선거리 (설계는 경로 길이)", "미로가 작아서 우선 직선거리를 씁니다", "planning/README"],
        ["한 번 보면 CONFIRMED", "집기 직전에 다시 관측하므로 잘못 본 것은 C3에서 걸러집니다", "planning/README"],
        ["Nav2 이름을 설정 파일에서 읽음", "Nav2 설정(nav2.yaml)은 path-planner 브랜치에서 고칩니다. 이름을 코드에 박지 않고 두 파일을 같이 바꾸려고", "설계 4.7, 커밋 fe6ef94"],
        group("작업"),
        ["카메라 자세를 바닥 평면에서 구함 (floor_geometry)", "관측 자세에서 카메라 광축이 URDF 계산으로는 15.2°, 실제는 56.7°(41° 차이)입니다. 그대로 쓰면 물체가 24 cm 앞, 33 cm 위에 찍힙니다. 원인을 고치기 전에도 위치를 맞추려고", "설계 4.4, 손목 카메라 실험 12-02"],
        ["재활용함은 설정 좌표 기본 (검출도 지원)", "든 물체가 손목 카메라를 가려 들고 찾기(S2)가 안 될 수 있습니다", "설계 9.6"],
        ["운반 자세 = 주행 자세", "아직 정하지 않았습니다 " + UNDEC, "설계 9.6"],
        group("실패 처리 (코드별)"),
        ["F10 물체 없음 → 다음 탐색 지점", "물체가 없는 것은 그 자리에 없다는 뜻이라 다른 지점을 봅니다. 지점이 없으면 DONE", "설계 7절"],
        ["F11 종류 불확실 → 가까이 가서 다시 보기", "unknown은 가까이 가서 다시 관측한 뒤 정합니다", "설계 4.1, 7절"],
        ["F20 잡기 불가 → 다른 방향에서 접근", "방향을 바꾸는 이유는 " + NOREC, "설계 3절 표, 7절"],
        ["F21 빈손 → 3회 재시도", "팀 초안을 그대로 따랐습니다", "state-machine-and-narration.md 3절"],
        ["F31 밖으로 떨어짐 → SEARCH", "떨어진 물체를 새 물체로 등록해서 다시 집습니다", "설계 7절"],
        ["F40 재활용함만 FAULT (물체 · 탐색 지점은 건너뜀)", NOREC + " 들고 있는 물체를 넣을 다른 곳이 없어서로 보입니다 " + GUESS, "설계 9.2.3 P5"],
        ["S10 search의 H 코드 → 복구 없는 FAULT", "전에는 F90으로 바뀌어 복구 가능한 고장이 됐습니다. H 코드는 복구하지 않는다는 규칙 5에 맞췄습니다(C10 · L7과 같음)", "커밋 cd4a97a, 설계 9.2.2"],
        ["미션 중 고장 3회까지 복구", NOREC, "설계 9.4"],
        group("정책 D1–D8"),
        ["D1 경로 계산 시간 초과 = 경로 없음 (P7)", "Pi에서 계산이 길어지는 것도 목표가 어렵다는 뜻입니다", "설계 9.7"],
        ["D2 추종 시간 초과 = 막힘 (K8)", "둘 다 \"가고 있는데 못 감\"입니다", "설계 9.7"],
        ["D3 출발점이 장애물 칸 → 빼내기 1회 (P6)", "접근 방향을 바꿔도 출발점 문제는 안 풀립니다", "설계 9.7"],
        ["D4 결과 없음 · 거부 · 남이 취소 → F90, 재시도 없음", "실행기 · 서버 버그나 통신 문제라 같은 요청을 다시 해도 같을 가능성이 큽니다", "설계 9.7"],
        ["D5 success와 fault가 같이 오면 success", "동작은 됐으니 미션은 진행합니다", "설계 9.7"],
        ["D6 집기 · 놓기 시간 초과 = F90", "빈손(F21)인지 모릅니다. 복구 단계에서 그리퍼로 확인합니다", "설계 9.7"],
        ["D7 재개할 때 그리퍼 실측을 믿음 (W2)", "멈춘 동안 사람이 물체를 꺼냈을 수 있습니다", "설계 9.7"],
        ["D8 DONE에서 껐다 켜도 DONE", "끝난 미션이 저절로 다시 시작하면 안 됩니다", "설계 9.7"],
        group("상위 SM"),
        ["배터리 11.0 V (경고 11.2 V)", "방전 곡선을 재기 전의 임시값입니다", "설계 2절"],
        ["토픽 0.5 s 무수신 → H05", "<code>/scan</code>은 10 Hz, <code>/odom</code> · <code>/joint_states</code>는 약 21 Hz입니다. 끊기면 OpenCR 통신 문제(방전 증상)입니다", "설계 2절"],
        ["<code>map → odom</code> 0.5 s, 시계 차 0.2 s → H06", "Cartographer가 PC에서 Wi-Fi로 50 Hz로 보내서 늦을 수 있습니다. 시계가 0.19 s 틀어져 좌표 변환이 무너진 사례(12-02)가 있습니다", "설계 2절, mission.yaml"],
        ["H07 비상 정지 코드", "팀 코드표에 비상 정지가 없어서 더했습니다", "설계 7절"],
        ["카메라 감시는 SEARCH · PICK · PLACE에서만, 지금 꺼짐", "카메라를 쓰는 단계에서만 봅니다. 실물 미션이 카메라를 쓰기 시작하면 켭니다", "설계 2절, mission.yaml"],
        ["H01 · H02를 상위 SM이 직접 감지하지 않음", "드라이버가 알려 줘야 하는데 아직 그런 출력이 없습니다", "설계 2절, hardware 패키지 확인"],
        ["FAULT 때 바퀴 컨트롤러 끄고 팔 토크 유지", "바퀴는 세웁니다. 팔은 물체를 든 채일 수 있어 접지 않습니다", "설계 2절"],
        ["FAULT 중 <code>/odom</code>을 감시에서 뺌", "바퀴 컨트롤러를 끄면 <code>/odom</code>도 끊깁니다. 빼지 않으면 리셋이 영원히 거부됩니다(12-03 mock 시험)", "설계 2절"],
        ["받은 적 없는 항목은 \"준비 안 됨\" (시작만 거부)", "bringup보다 먼저 띄워도 되게 하려고", "state/README"],
        ["FAULT 래치 (<code>/hw/reset</code> 전에는 안 나감)", NOREC + " 사람이 원인을 확인한 뒤 다시 움직이게 하려는 것으로 보입니다 " + GUESS, "설계 2절"],
    ], cls="reasons")

# ======================= Mission Flow tab (step 1 design draft) =======================
# Spliced into make_sm_changes.py just before `page = f'''`. Uses svg(), tag(), table(), colours from there.
import html as _html

NEW = tag("추가")


def table_g(head, rows, cls=""):
    """table() with group rows: a plain string row becomes one full-width group header."""
    h = "".join(f"<th>{c}</th>" for c in head)
    out = []
    for r in rows:
        if isinstance(r, str):
            out.append(f'<tr class="grp"><td colspan="{len(head)}"><b class="grp">{r}</b></td></tr>')
        else:
            out.append("<tr>" + "".join(f"<td>{c}</td>" for c in r) + "</tr>")
    b = "\n".join(out)
    return f'<div class="table-wrap"><table class="{cls}"><thead><tr>{h}</tr></thead><tbody>\n{b}\n</tbody></table></div>'


# ---- charts -------------------------------------------------------------------------------------------------
chart_phase = svg(f'''digraph G {{ {COMMON}
  rankdir=LR; nodesep=0.5; ranksep=0.35;
  node [width=1.5, height=0.7, fontsize=14];
  edge [fontsize=12];
  w [label="WAIT\\n시작", fillcolor="{F_SAME}"];
  a [label="① 함 방향 전진\\n길 확보 · 물체 기록", fillcolor="{F_ADD}", color="{GREEN}"];
  b [label="② 함 확인 · 투입\\nAprilTag로 재질", fillcolor="{F_ADD}", color="{GREEN}"];
  c [label="③ 기록 물체 수거", fillcolor="{F_SAME}"];
  e [label="④ Frontier 탐색\\n못 찾은 종류만", fillcolor="{F_ADD}", color="{GREEN}"];
  r [label="⑤ 출발점 복귀", fillcolor="{F_ADD}", color="{GREEN}"];
  d [label="DONE", fillcolor="{F_SAME}"];
  w -> a [label=" N1"];
  a -> b [label=" N8\\n 함 도착"];
  b -> c [label=" N11\\n 함 3개 확정"];
  c -> r [label=" N15\\n 3개 투입"];
  c -> e [label=" N16\\n 못 찾은 종류"];
  e -> c [label=" N17\\n 새 물체", constraint=false];
  e -> r [label=" N18\\n frontier 없음"];
  r -> d [label=" N19"];
}}''')

chart_flow = svg(f'''digraph G {{ {COMMON}
  rankdir=TB; nodesep=0.45; ranksep=0.42; newrank=true;
  node [width=2.4, height=0.56, fontsize=13];
  edge [fontsize=11];
  wait [label="WAIT\\n첫 RUN: 출발점 기록", fillcolor="{F_SAME}"];
  subgraph cluster_a {{ label="① 함 방향 전진 (ADVANCE)"; style="rounded"; color="#c9d3dc"; fontsize=13; fontcolor="#425365";
    a_pp [label="PATH_PLANNING\\ntask BIN_VIEW", fillcolor="{F_CHG}", color="{AMBER}"];
    a_pt [label="PATH_TRACKING\\n주행 중 검출 · 탐색 지도 누적", fillcolor="{F_CHG}", color="{AMBER}"];
    a_clear [label="CLEAR_PATH\\n막는 물체를 경로 뒤로", fillcolor="{F_ADD}", color="{GREEN}"];
    a_obj [label="OBJECT → PICK → 후진\\n(세 번째 물체)", fillcolor="{F_SAME}"];
  }}
  subgraph cluster_b {{ label="② 함 확인 · 투입 (BINS)"; style="rounded"; color="#c9d3dc"; fontsize=13; fontcolor="#425365";
    b_check [label="BIN_CHECK\\nAprilTag → 함 재질", fillcolor="{F_ADD}", color="{GREEN}"];
    b_place [label="BIN → PLACE → 후진\\n(들고 있는 물체)", fillcolor="{F_SAME}"];
    b_next [label="PATH_PLANNING → TRACKING\\ntask BIN_VIEW (다음 함)", fillcolor="{F_CHG}", color="{AMBER}"];
  }}
  subgraph cluster_c {{ label="③ 기록 물체 수거 (COLLECT)"; style="rounded"; color="#c9d3dc"; fontsize=13; fontcolor="#425365";
    c_sel [label="다음 목표\\n(phase 규칙)", shape=diamond, style="filled", fillcolor="#f7f9fb", width=1.9, height=0.9];
    c_cycle [label="OBJECT → PICK → 후진\\n→ BIN → PLACE → 후진", fillcolor="{F_SAME}"];
  }}
  subgraph cluster_e {{ label="④ Frontier 탐색 (EXPLORE)"; style="rounded"; color="#c9d3dc"; fontsize=13; fontcolor="#425365";
    e_exp [label="EXPLORE\\nexplore_lite, 입력 = 탐색 지도", fillcolor="{F_ADD}", color="{GREEN}"];
  }}
  subgraph cluster_r {{ label="⑤ 출발점 복귀 (RETURN)"; style="rounded"; color="#c9d3dc"; fontsize=13; fontcolor="#425365";
    r_home [label="PATH_PLANNING → TRACKING\\ntask HOME", fillcolor="{F_CHG}", color="{AMBER}"];
    r_done [label="DONE\\n결과 보고", fillcolor="{F_SAME}"];
  }}
  fault [label="FAULT\\n기존 R1–R4", fillcolor="{F_FAULT}", color="{RED}"];
  wait -> a_pp [label=" N1"];
  a_pp -> a_pt [label=" P1"];
  a_pt -> a_clear [label=" N3 막힘 · 빈손"];
  a_clear -> a_pp [label=" N5 · N6\\n 재계획"];
  a_pt -> a_obj [label=" N7 3종 다 발견"];
  a_obj -> a_pp [label=" 후진 끝"];
  a_pt -> b_check [label=" N8 도착"];
  b_check -> b_place [label=" N9 재질 같음"];
  b_check -> b_next [label=" N10 미확인 함"];
  b_place -> b_next [label=" 미확인 함 남음"];
  b_next -> b_check [label=" 도착"];
  b_check -> c_sel [label=" N11\\n 함 3개 확정"];
  b_place -> c_sel [label=" 함 3개 확정"];
  c_sel -> c_cycle [label=" N14 기록 물체 남음"];
  c_cycle -> c_sel [label=" 후진 끝"];
  c_sel -> e_exp [label=" N16 못 찾은 종류"];
  e_exp -> c_sel [label=" N17 새 물체"];
  c_sel -> r_home [label=" N15 3개 투입"];
  e_exp -> r_home [label=" N18 frontier 없음"];
  r_home -> r_done [label=" N19 도착"];
  a_obj -> b_check [style=invis]; a_clear -> b_check [style=invis];
  b_next -> c_sel [style=invis]; c_cycle -> r_home [style=invis];
  edge [color="{GRAY}", style=dashed, fontcolor="#4b5866"];
  a_pt -> a_pp [label=" N4 막힘 ·\\n 들고 있음"];
  b_check -> b_check [label=" N12 다시 보기"];
  edge [color="{RED}", style=dashed, fontcolor="{RED}"];
  b_check -> fault [label=" N13 F32"];
}}''')

chart_obj = svg(f'''digraph G {{ {COMMON}
  rankdir=LR; nodesep=0.45; ranksep=0.7;
  node [width=1.45, height=0.58, fontsize=12, fillcolor="{F_SAME}"];
  edge [fontsize=11];
  m [label="MISSING\\n못 찾음", fillcolor="{F_ADD}", color="{GREEN}", style="rounded,filled,dashed"];
  d [label="DETECTED\\n지도 기록"];
  c [label="CONFIRMED\\n종류 확정"];
  cl [label="CLEARING\\n경로 정리 중", fillcolor="{F_ADD}", color="{GREEN}"];
  rl [label="RELOCATED\\n옮겨 둠", fillcolor="{F_ADD}", color="{GREEN}"];
  p [label="PICKED\\n운반 중"];
  pl [label="PLACED\\n투입 완료"];
  u [label="UNREACHABLE\\n건너뜀", fillcolor="#f2f4f6"];
  m -> d [label=" 첫 검출"];
  d -> c [label=" 종류 확정"];
  c -> cl [label=" N3 경로 막음"];
  cl -> rl [label=" N5 옮김"];
  c -> p [label=" C7"];
  rl -> p [label=" C7"];
  p -> pl [label=" L3 · L4"];
  edge [color="{GRAY}", style=dashed, fontcolor="#4b5866"];
  cl -> c [label=" N6 실패, 제자리"];
  p -> d [label=" 떨어뜨림 G2 · L5 · L6"];
  c -> u [label=" P3 · C5 · C9"];
}}''')

chart_bin = svg(f'''digraph G {{ {COMMON}
  rankdir=LR; nodesep=0.45; ranksep=0.9;
  node [width=1.6, height=0.6, fontsize=12, fillcolor="{F_SAME}"];
  edge [fontsize=11];
  un [label="UNKNOWN\\n설정의 대략 위치만"];
  ch [label="CHECKING\\n태그 보는 중", fillcolor="{F_CHG}", color="{AMBER}"];
  co [label="CONFIRMED\\n태그로 확정", fillcolor="{F_ADD}", color="{GREEN}"];
  fa [label="FAILED\\n→ F32, 미션 정지", fillcolor="{F_FAULT}", color="{RED}"];
  un -> ch [label=" BIN_VIEW 도착"];
  ch -> co [label=" N9–N11 인식"];
  ch -> fa [label=" N13 다시 보기 소진", color="{RED}", fontcolor="{RED}", style=dashed];
  ch -> ch [label=" N12 다시 보기", color="{GRAY}", style=dashed, fontcolor="#4b5866"];
}}''')

# ---- tables -------------------------------------------------------------------------------------------------
f_map = table(
    ["순서", "운영 단계 (팀 운영안)", "미션 단계", "상태 기계에서", "지금 코드와 비교"],
    [
        ["1", "로봇 시작", "–", "WAIT. 첫 RUN에서 출발점 기록", "출발점 기록 " + NEW],
        ["2", "함 방향으로 길 확보 · 탐색", "① ADVANCE", "PATH_PLANNING · PATH_TRACKING (task <b>BIN_VIEW</b>) + 주행 중 검출",
         "task " + NEW + " 주행 중 검출 " + NEW + "<br>지금은 SEARCH에서 멈춰 서서 팔로 스캔"],
        ["3", "경로 방해 물체 처리", "① ADVANCE", "<b>CLEAR_PATH</b> (<code>RelocateObject</code> 한 번 호출, 담당 별도)", "상태 " + NEW],
        ["4", "함까지 계속 이동", "① ADVANCE", "PATH_TRACKING. 3종이 다 보이면 OBJECT → PICK → 후진 뒤 이어서 감", "기존 상태 다시 씀"],
        ["5", "함 재질 확인", "② BINS", "<b>BIN_CHECK</b> (AprilTag ID → 재질)", "상태 " + NEW + "<br>지금은 설정 파일이나 검출로 함 종류를 앎"],
        ["6", "운반 중인 물체 투입", "② BINS", "task BIN → PLACE → 후진", "기존 그대로"],
        ["7", "기록된 물체 수거 · 분류", "③ COLLECT", "OBJECT → PICK → 후진 → BIN → PLACE → 후진", "기존 흐름 그대로"],
        ["8", "Frontier 탐색", "④ EXPLORE", "<b>EXPLORE</b> (explore_lite, 입력 = 탐색 지도)", "상태 " + NEW + "<br>지금은 탐색 지점(task SEARCH_VIEWPOINT)"],
        ["9", "출발점 복귀", "⑤ RETURN", "task <b>HOME</b> → DONE", "task " + NEW + "<br>DONE은 복귀한 뒤로"],
    ])

f_states = table(
    ["상태", "구분", "들어갈 때 하는 일", "끝내는 이벤트"],
    [
        ["WAIT", tag("변경"), "상위 RUN을 기다림. <b>첫 RUN에서 출발점을 기록</b>(설정에 없을 때)", "<code>hw.run</code>"],
        ["SEARCH", tag("변경"), "멈춰 서서 팔 스캔. 역할이 줄어듦: 가까이서 다시 보기(F11), 탐색 지도의 빈 곳 메우기", "<code>search.result</code>"],
        ["PATH_PLANNING", tag("변경"), "기존과 같음. task BIN_VIEW · HOME이 늘어남", "<code>plan.result</code>"],
        ["PATH_TRACKING", tag("변경"), "기존 주행 + <b>주행 중 검출(observer)</b> + <b>경로 막힘 감시</b>",
         "<code>track.result</code>, <code>observe.blocking</code>, <code>observe.new_object</code>"],
        ["<b>CLEAR_PATH</b>", NEW, "경로를 막는 물체를 집어 지나온 경로 뒤쪽에 내려놓음. <code>RelocateObject</code> action 한 번(담당 별도)", "<code>clear.result</code>"],
        ["<b>BIN_CHECK</b>", NEW, "함 가운데 AprilTag 검출을 기다림 → ID를 재질로 바꿈. 태그 위치로 함의 정확한 자세도 얻음", "<code>tag.result</code>"],
        ["PICK", tag("유지"), "기존과 같음", "<code>pick.result</code>"],
        ["PLACE", tag("유지"), "기존과 같음. 넣을 함은 태그로 정한 함", "<code>place.result</code>"],
        ["<b>EXPLORE</b>", NEW, "explore_lite를 켬(<code>explore/resume</code> true). 주행 중 검출은 계속", "<code>explore.status</code>, <code>observe.new_object</code>"],
        ["FAULT", tag("유지"), "기존과 같음. 복구 뒤 갈 곳만 미션 단계를 봄", "<code>recovery.result</code>"],
        ["DONE", tag("변경"), "<b>출발점에 도착한 뒤</b> 결과 보고(넣은 개수, 못 찾은 종류)", "<code>/mission/reset</code>만"],
    ])

f_trans = table_g(
    ["ID", "지금 상태", "이벤트 · 조건", "동작", "다음"],
    [
        "시작",
        ["N1", "WAIT", "<code>hw.run</code>, 처음", "출발점 기록(설정 없으면 지금 위치), 단계 = ADVANCE, task = BIN_VIEW(가장 가까운 미확인 함)", "PATH_PLANNING"],
        ["N2", "WAIT", "<code>hw.run</code>, 재개", "단계 유지, 그리퍼 실측 우선(D7). 들고 있으면 함 쪽, 아니면 그 단계의 다음 목표", "PATH_PLANNING"],
        "① 함 방향 전진 (ADVANCE)",
        ["N3", "PATH_TRACKING", "<code>observe.blocking</code> ∧ 빈손 ∧ 아직 옮긴 적 없는 물체", "추종 취소, 그 물체 CLEARING", "CLEAR_PATH"],
        ["N4", "PATH_TRACKING", "<code>observe.blocking</code> ∧ (들고 있음 ∨ 이미 옮긴 물체(RELOCATED))", "그 물체를 장애물로 두고 돌아가는 경로로 재계획. 같은 물체를 두 번 옮기지 않음 [D12]", "PATH_PLANNING"],
        ["N5", "CLEAR_PATH", "<code>clear.result</code> 성공", "물체 RELOCATED, 새 위치 기록, 같은 BIN_VIEW로 재계획", "PATH_PLANNING"],
        ["N6", "CLEAR_PATH", "<code>clear.result</code> 실패 · 시간 초과", "물체를 그 자리 장애물로 두고 돌아가는 경로로 재계획. 그런 경로도 없으면 기존 P 규칙(F40)", "PATH_PLANNING"],
        ["N7", "PATH_TRACKING (BIN_VIEW)", "<code>observe.new_object</code> ∧ 3종 모두 찾음 ∧ 빈손", "추종 취소, task = OBJECT(세 번째). 후진 뒤 BIN_VIEW로 돌아옴 [D11]", "PATH_PLANNING"],
        ["N8", "PATH_TRACKING (BIN_VIEW)", "<code>track.result</code> ARRIVED", "단계 = BINS(처음이면), 함 CHECKING", "BIN_CHECK"],
        "② 함 확인 · 투입 (BINS)",
        ["N9", "BIN_CHECK", "태그 인식 ∧ 들고 있음 ∧ 재질 같음", "함 CONFIRMED(재질, 정확한 위치), task = BIN [D18]", "PATH_PLANNING → PLACE"],
        ["N10", "BIN_CHECK", "태그 인식 ∧ (빈손 ∨ 재질 다름) ∧ 미확인 함 남음", "함 CONFIRMED, task = BIN_VIEW(다음 함)", "PATH_PLANNING"],
        ["N11", "BIN_CHECK", "태그 인식 ∧ 함 3개 모두 CONFIRMED", "들고 있으면 task = BIN(맞는 함), 빈손이면 단계 = COLLECT", "PATH_PLANNING"],
        ["N12", "BIN_CHECK", "인식 실패 ∧ 다시 보기 남음(<code>retries</code> 2)", "보는 방향을 바꿈(attempt++)", "BIN_CHECK"],
        ["N13", "BIN_CHECK", "인식 실패 ∧ 다시 보기 소진", "함 FAILED, F32(복구 불가) → 기존 R2–R4로 상위 FAULT, 미션 정지. 소거법은 쓰지 않음 [D10]", "FAULT"],
        "③ 기록 물체 수거 (COLLECT)",
        ["N14", "후진 끝(K5) · N11", "기록된 물체 남음(CONFIRMED · RELOCATED)", "task = OBJECT(가장 가까운 것). 뒤는 기존 K2 → C7 → K5 → K3 → L3", "PATH_PLANNING"],
        ["N15", "후진 끝(K5)", "3개 모두 PLACED", "단계 = RETURN, task = HOME", "PATH_PLANNING"],
        ["N16", "후진 끝(K5) · N11", "기록된 물체 없음 ∧ 못 찾은 종류 남음", "단계 = EXPLORE", "EXPLORE"],
        "④ Frontier 탐색 (EXPLORE)",
        ["N17", "EXPLORE", "<code>observe.new_object</code> (못 찾은 종류)", "탐색 멈춤(<code>explore/resume</code> false), 단계 = COLLECT", "PATH_PLANNING"],
        ["N18", "EXPLORE", "<code>explore.status</code> complete ∨ 시간 초과", "탐색 멈춤, 못 찾은 종류 기록(F50), 단계 = RETURN [D14]", "PATH_PLANNING"],
        "⑤ 출발점 복귀 (RETURN)",
        ["N19", "PATH_TRACKING (HOME)", "<code>track.result</code> ARRIVED", "결과 보고", "DONE"],
        "기존 행에서 바뀌는 것",
        ["W1–W3", "WAIT", "–", "N1 · N2로 바뀜", "–"],
        ["S1–S6", "SEARCH", "–", "결과 뒤 갈 곳은 단계 규칙(N14–N16)을 따름. 탐색 지점(S5 · S6) 역할은 EXPLORE가 맡음", "–"],
        ["C7 · K5", "PICK · PATH_TRACKING", "–", "후진 뒤 할 일: 들고 있으면 <b>함 재질을 알면 BIN, 모르면 BIN_VIEW</b>. 빈손이면 그 단계의 다음 목표", "–"],
        ["L4", "PLACE", "–", "3개째를 넣으면 DONE이 아니라 RETURN(N15)", "–"],
        ["L1 · L2", "PLACE", "–", "함 종류를 태그로 정하므로 다시 정의해야 함(종류가 다르다고 나오면 BIN_CHECK로 다시 확인)", "–"],
        ["R1", "FAULT", "–", "복구 뒤 갈 곳은 C7 · K5와 같은 규칙", "–"],
        ["그 밖", "–", "–", "G1–G3, P1–P8, K6–K11, C1–C6 · C8–C12, L3 · L5–L9, R2–R4는 그대로", "–"],
    ], cls="trans")

f_obj = table(
    ["상태", "뜻", "운영안 이름", "메시지"],
    [
        ["MISSING", "그 종류를 아직 못 봄. 종류별 칸(can · bottle · carton)이 비어 있음", "미발견", NEW + " 종류별 칸의 상태(FloorObject에는 없음)"],
        ["DETECTED", "한 번 봄, 위치 기록. 떨어뜨린 물체도 여기로 돌아감(위치를 다시 찾음)", "지도 기록", "기존 <code>STATUS_DETECTED=0</code>"],
        ["CONFIRMED", "종류 확정. 수거 대상", "지도 기록", "기존 <code>STATUS_CONFIRMED=1</code>"],
        ["CLEARING", "경로를 막아서 옮기는 중(N3)", "경로 정리 중", NEW + " <code>STATUS_CLEARING=5</code>"],
        ["RELOCATED", "경로 뒤쪽에 옮겨 둠. 새 위치로 수거 대상(N5)", "임시 이동", NEW + " <code>STATUS_RELOCATED=6</code>"],
        ["PICKED", "들고 있음", "운반 중", "기존 <code>STATUS_PICKED=2</code>"],
        ["PLACED", "함에 넣음", "투입 완료", "기존 <code>STATUS_PLACED=3</code>"],
        ["UNREACHABLE", "경로 없음 · 집기 실패로 건너뜀", "–", "기존 <code>STATUS_UNREACHABLE=4</code>"],
    ])

f_bin = table(
    ["상태", "뜻", "메시지"],
    [
        ["UNKNOWN", "설정의 대략 위치만 앎. 재질 모름(<code>bin_class</code>는 빈 문자열)", NEW + " <code>RecycleBin.status</code> <code>STATUS_UNKNOWN=0</code>, <code>int32 tag_id</code>(CONFIRMED일 때만 유효)"],
        ["CHECKING", "BIN_VIEW로 가서 태그를 보는 중", NEW + " <code>STATUS_CHECKING=1</code>"],
        ["CONFIRMED", "태그 ID로 재질 확정. 태그 위치로 함 자세도 정확히 앎", NEW + " <code>STATUS_CONFIRMED=2</code>"],
        ["FAILED", "다시 보기를 다 써도 태그를 못 읽음 → F32로 미션 정지(소거법 안 씀)", NEW + " <code>STATUS_FAILED=3</code>"],
    ])

f_done = table(
    ["조건", "판정", "쓰는 곳"],
    [
        ["물체 3종 찾음", "종류별 칸 3개 모두 위치를 앎(MISSING 없음)", "N7 세 번째 바로 집기, N16 탐색 여부"],
        ["함 3개 확인", "3개 모두 CONFIRMED(<code>MissionState.bins_confirmed</code> = 3)", "N11 수거 시작"],
        ["물체 3개 투입", "종류별 칸 3개 모두 PLACED(<code>objects_placed</code> = 3)", "N15 복귀 시작"],
        ["미션 완료", "3개 투입 뒤 출발점 도착", "N19 → DONE (3/3)"],
        ["부분 완료", "탐색이 끝났는데 MISSING이 남음 → 복귀 뒤 DONE. 못 찾은 종류는 F50의 <code>detail</code>로 보고", "N18 → N19 [D14]"],
        ["중단", "FAULT에서 복구 불가(R2–R4 → 상위 FAULT). 함 태그를 못 읽는 경우(F32)도 여기", "N13 · 기존 R2–R4"],
    ])

f_events = table(
    ["이벤트", "내는 곳", "언제"],
    [
        ["<code>observe.new_object</code>", "observer(주행 중 검출, PATH_TRACKING · EXPLORE에서)", "새 물체를 등록하거나, 못 찾은 종류를 처음 봄"],
        ["<code>observe.blocking</code>", "경로 막힘 감시", "기록된 물체가 남은 경로의 통로(몸 반폭 + 여유, 앞으로 <code>lookahead</code>까지) 안에 있음"],
        ["<code>tag.result</code>", "BIN_CHECK 모듈", "태그 인식(ID, 자세) 또는 실패"],
        ["<code>clear.result</code>", "CLEAR_PATH 모듈", "<code>RelocateObject</code> 결과(성공, 실제로 내려놓은 위치, fault)"],
        ["<code>explore.status</code>", "EXPLORE 모듈", "<code>explore/status</code>가 complete가 됨"],
        ["<code>tag · clear · explore</code> .timeout / .error", "planning_master", "기존 규칙(설계 9.2.2)과 같음"],
    ])

f_codes = table(
    ["코드", "뜻", "처리 (제안)"],
    [
        ["F32", "함 태그를 다시 보기를 다 써도 못 읽음", "FAULT, 복구 불가 → 미션 정지 [D10]"],
        ["F42", "경로 정리 실패(<code>RelocateObject</code> 실패)", "FAULT로 가지 않음. 돌아가는 경로로 재계획(N6), 그것도 없으면 F40 규칙"],
        ["F50", "탐색이 끝났는데 못 찾은 종류가 있음", "FAULT로 가지 않음. 복귀 뒤 DONE(N18 → N19). <code>detail</code> = 못 찾은 <code>FloorObject.CLASS_*</code> 이름을 쉼표로 이음(예: <code>bottle,carton</code>). DONE의 <code>MissionState.fault</code>와 DONE으로 가는 <code>MissionEvent</code>에 실림"],
    ])

DONE_T = '<span class="tag add">반영</span>'
LATER = '<span class="tag same">2단계</span>'
f_iface = table(
    ["대상", "바꾼 것", "이유", "상태"],
    [
        ["<code>MissionState.msg</code>",
         "상태 <code>CLEAR_PATH=8</code>, <code>BIN_CHECK=9</code>, <code>EXPLORE=10</code>(뒤에 붙임). <code>uint8 phase</code>와 <code>PHASE_*</code> 상수 6개. task <code>TASK_BIN_VIEW=5</code>, <code>TASK_HOME=6</code>. <code>uint8 bins_confirmed</code>",
         "기존 번호를 그대로 둬야 상위 SM 카메라 감시(<code>camera.mission_states: [1, 4, 5]</code>)와 기록 도구가 그대로 동작", DONE_T],
        ["<code>FloorObject.msg</code>", "<code>STATUS_CLEARING=5</code>, <code>STATUS_RELOCATED=6</code>", "물체 상태 표", DONE_T],
        ["<code>RecycleBin.msg</code>", "<code>uint8 status</code>(<code>STATUS_UNKNOWN · CHECKING · CONFIRMED · FAILED</code>), <code>int32 tag_id</code>. <code>tag_id</code>는 <code>status == STATUS_CONFIRMED</code>일 때만 유효: 태그 0번도 쓰고 필드 기본값도 0이라 값만으로는 판단하지 않음", "함 상태 표. 기존 <code>bin_class</code> · <code>pose</code> · <code>source</code>는 그대로", DONE_T],
        ["<code>FaultCode.msg</code>", "<code>F32_BIN_UNIDENTIFIED</code>, <code>F42_CLEAR_FAILED</code>, <code>F50_OBJECTS_MISSING</code>", "새 실패 · 보고", DONE_T],
        ["<code>RelocateObject.action</code>", "새 action(아래). 내려놓는 기준은 하나: 물체 중심이 남은 경로(<code>keep_clear</code>)에서 <code>clear_distance</code> 이상. 담당자가 미션 쪽과 맞춰 필드를 바꿀 수 있음 [D22]", "CLEAR_PATH를 한 번의 호출로. 상태 기계는 결과만 봄", DONE_T],
        ["<code>logicat_interfaces</code> 빌드", "<code>nav_msgs</code> 의존성 추가(<code>keep_clear</code> 경로)", "빌드, <code>logicat_mission</code> gtest 62개 통과(상태 기계 58 + 바닥 기하 4, 12-04). 집계는 <code>colcon test-result --test-result-base build/logicat_mission/test_results</code>", DONE_T],
        ["상위 SM 카메라 감시", "<code>mission_states</code>를 <code>[1, 3, 4, 5, 8, 9, 10]</code>으로", "주행 · 경로 정리 · 태그 확인 · 탐색 중에도 카메라를 씀. 주행 중 검출이 생길 때 바꿈(지금 바꾸면 주행 중 H03 감시만 켜짐)", LATER],
        ["AprilTag 입력", "<code>turtlebot3_manipulation_bringup/launch/gpu.launch.py</code>의 apriltag 프로필(Isaac ROS, tag36h11, <code>tag_size</code> 인자) 출력을 BIN_CHECK가 구독. 새 action 없음", "있는 설정을 다시 씀", '<span class="tag same">3단계</span>'],
        ["탐색 지도", "observer가 <code>/mission/coverage</code>(OccupancyGrid: 본 바닥 0, 벽 · 박스 100, 모름 −1)를 발행", "운영안 형식 그대로", LATER],
        ["explore_lite",
         "<code>costmap_topic: /mission/coverage</code>, <code>return_to_init: false</code>(복귀는 미션이 함). 노드가 뜨자마자 탐색을 시작하므로 \"멈춘 채 시작\" 파라미터를 vendor 패치(<code>vendor/patches/</code>)로 더하고 <code>explore/resume</code>으로 켜고 끔",
         "explore_lite는 값 0만 빈칸으로 봄 → 탐색 지도 형식과 맞음. LiDAR 지도는 미로를 다 그리면 frontier가 안 남음", '<span class="tag same">4단계</span>'],
    ])

USER = '<span class="tag add">결정 12-04</span>'
PLAN = '<span class="tag same">운영안</span>'
ADOPT = '<span class="tag same">제안 채택</span>'
OPEN = '<span class="tag warn">미정</span>'
f_dec = table(
    ["번호", "질문", "결정", "근거"],
    [
        ["D21", "새 동작을 새 상태로 둘까, 기존 상태 + task로 둘까?", "새 상태 3개: CLEAR_PATH=8, BIN_CHECK=9, EXPLORE=10(기존 번호 뒤에 붙임)", USER],
        ["D10", "함 태그를 못 읽으면? 세 번째 함은?", "보는 방향을 바꿔 2번 더 보고, 그래도 못 읽으면 F32로 미션 정지. 소거법은 쓰지 않고 세 함 모두 태그로 확인", USER],
        ["D14", "탐색이 끝났는데 물체가 모자라면?", "찾은 것만 넣고 출발점으로 복귀 → DONE(부분 완료). 못 찾은 종류는 F50으로 기록(FAULT 아님)", USER],
        ["D22", "경로 정리 연결 규약(<code>RelocateObject</code>)은?", "초안대로 action 파일을 만들어 둠. 담당자가 미션 쪽과 맞춰 바꿀 수 있음. 내려놓는 기준은 하나: 물체 중심이 남은 경로(<code>keep_clear</code>)에서 <code>clear_distance</code> 이상. 지나온 경로 위는 됨(운영안 2절 3행)", USER],
        ["D11", "세 번째 물체를 \"바로\" 집는 범위는?", "발견하면 바로 집음. 거리 한도 없음", PLAN + " 2절&nbsp;4행"],
        ["D18", "들고 있는 물체의 함이 확인되면 바로 넣을까?", "예. 나머지 함은 넣은 뒤 확인", PLAN + " 2절&nbsp;6행"],
        ["D19", "무작위 박스(20.5 × 20.5 × 7 cm)는 LiDAR에 보이나?", "세워서 배치 → 높이 20.5 cm라 LiDAR(높이 0.132 m)에 보임. Nav2 장애물로 충분", PLAN + " 4절"],
        ["D9", "함을 어떤 순서로 확인할까?", "가장 가까운 미확인 함부터", ADOPT],
        ["D12", "물체를 들고 있는데 다른 물체가 경로를 막으면?", "그 물체를 장애물로 두고 돌아가는 경로로 재계획", ADOPT],
        ["D13", "같은 종류가 두 곳에서 보이면?", "5 cm 안이면 합침(<code>merge_distance</code>). 멀면 신뢰도 높은 쪽을 쓰고 다른 쪽은 후보로 두었다가 다시 볼 때 정리", ADOPT],
        ["D15", "출발점은?", "설정 좌표가 없으면 첫 <code>/hw/start</code> 때 로봇 위치", ADOPT],
        ["D17", "경로를 \"막는다\"의 기준은?", "남은 경로 앞 1.0 m 안, 경로에서 몸 반폭(0.158 m) + 0.05 m 안. 값은 시험하며 조정", ADOPT],
        ["D16", "주행 중 검출할 때 팔 자세는?", "2단계 시작 전에 정함. 그 자세의 footprint도 같이", OPEN],
        ["D20", "AprilTag 크기 · ID · 재질 대응 값은?", "형식은 확정(8절). 값은 나중에 정함", OPEN + " 값만"],
    ])

f_next = table(
    ["단계", "할 일", "상태"],
    [
        ["1단계", "규칙(전이 N1–N19, 종료 조건, 물체 · 함 상태)과 인터페이스 확정. 메시지 · action 반영, 빌드 · 기존 시험 통과", '<span class="tag add">반영</span>'],
        ["2단계", "D16(주행 중 팔 자세)을 정한 뒤 observer(주행 중 검출 · 탐색 지도)", '<span class="tag same">다음</span>'],
        ["3단계", "BIN_VIEW · BIN_CHECK · CLEAR_PATH 전이, AprilTag 연결", "–"],
        ["4단계", "COLLECT · EXPLORE · RETURN 전이, explore_lite 패치", "–"],
        ["5단계", "N1–N19 단위 시험(행 ID = 시험 이름), mock 미션 시험", "–"],
    ])

cfg_yaml = _html.escape("""planning_master:
  ros__parameters:
    mission:                      # 새 묶음: 미션 단계
      # home_pose: [x, y, yaw_deg]          # 출발점(map). 빼 두면 첫 /hw/start 때 로봇 위치 (D15)
      object_classes: ["can", "bottle", "carton"]   # 종류별 1개, FloorObject.CLASS_* 이름

    bin_check:                    # 새 모듈: BIN_CHECK
      detections_topic: /tag_detections   # gpu.launch.py apriltag 프로필 출력 (토픽 이름 확인 필요)
      tag_family: tag36h11
      tag_size: 0.06              # 태그 한 변 [m] (실물 확인 필요. sim 소품은 60 mm)
      tag_ids: [0, 1, 2]          # 나중에 정함
      tag_materials: ["can", "plastic", "paper"]    # tag_ids와 같은 순서. RecycleBin.BIN_* 이름
      view_distance: 0.6          # 태그를 볼 때 함 앞에 서는 거리 [m] (미정)
      retries: 2                  # 보는 방향을 바꿔 다시 볼 횟수. 다 쓰면 F32로 정지 (D10)
      timeout: 5.0                # 한 번 볼 때 기다리는 시간 [s] (미정)

    observer:                     # 새 모듈: 주행 중 검출 + 탐색 지도
      period: 1.0                 # Detect 주기 [s] (미정)
      max_range: 1.0              # 이 거리 안에서 본 바닥만 "탐색함" [m] (실험으로 정함)
      coverage_topic: /mission/coverage

    clear_path:                   # 새 모듈: CLEAR_PATH
      action: /relocate_object
      lookahead: 1.0              # 남은 경로 중 이만큼 앞까지 막힘 검사 [m] (D17)
      corridor_margin: 0.05       # 몸 반폭 0.158 m에 더하는 여유 [m] (D17)
      clear_distance: 0.25        # 내려놓은 물체 중심 ↔ 남은 경로 최소 거리 [m]: 몸 반폭 0.158 + 여유 0.05 + 물체 반지름 (미정)
      drop_back: 0.4              # 지나온 경로를 따라 이만큼 이상 뒤에서 clear_distance를 지키는 첫 점을 drop_hint로 [m]

    explore:                      # 새 모듈: EXPLORE
      resume_topic: /explore/resume
      status_topic: /explore/status
      timeout: 300.0              # [s]

    target_planner:               # 기존 묶음
      # bin_poses: [x, y, yaw_deg, ...]     # 기존 항목을 함의 "대략" 위치로 씀
      # bin_classes는 빼 둠: 재질은 태그로 정함
""")

relocate_action = _html.escape((OUT.resolve().parent.parent / "logicat_interfaces/action/RelocateObject.action").read_text(encoding="utf-8"))

TAB_SCRIPT = """<script>
(function(){
  var tabs=[].slice.call(document.querySelectorAll('[role=tab]'));
  function show(id, target){
    tabs.forEach(function(t){
      var on=t.getAttribute('aria-controls')===id;
      t.setAttribute('aria-selected', on?'true':'false');
      t.tabIndex=on?0:-1;
      document.getElementById(t.getAttribute('aria-controls')).hidden=!on;
    });
    if(target){var el=document.getElementById(target); if(el) el.scrollIntoView();}
  }
  function fromHash(){
    var h=decodeURIComponent(location.hash.slice(1));
    if(h==='flow'){show('tab-flow');return;}
    if(h==='current'||!h){show('tab-current');return;}
    var el=document.getElementById(h); if(!el) return;
    var panel=el.closest('.tabpanel'); if(panel) show(panel.id, h);
  }
  tabs.forEach(function(t, i){
    t.addEventListener('click',function(){
      var id=t.getAttribute('aria-controls'); show(id);
      history.replaceState(null,'',id==='tab-flow'?'#flow':'#current');
    });
    t.addEventListener('keydown',function(e){
      if(e.key!=='ArrowRight'&&e.key!=='ArrowLeft') return;
      var n=tabs[(i+(e.key==='ArrowRight'?1:tabs.length-1))%tabs.length]; n.focus(); n.click();
    });
  });
  window.addEventListener('hashchange',fromHash);
  fromHash();
})();
</script>"""

FLOW_TAB = f'''</div>

<div class="tabpanel" id="tab-flow" role="tabpanel" aria-labelledby="t-flow" hidden>
<section class="panel" id="f-top">
  <p class="lead"><b>1단계 확정안 (2026-12-04).</b> 결정은 10절, 메시지 · action은 <code>logicat_interfaces</code>에 반영했습니다. 운영안은 <code>docs/mission-bin-first-plan.md</code> 1–4절입니다. 지금 상태 기계를 최대한 다시 씁니다. 주행 · 집기 · 놓기 상태와 task 방식은 그대로 두고, 미션 단계(phase) 5개 · 상태 3개 · task 2개를 더합니다. N번호는 구현할 때 행 ID와 시험 이름으로 씁니다. [D번호]는 10절의 결정입니다(D1–D8은 기존 설계 문서에 있음).</p>
  <div class="cards">
    <div><b>미션 단계 (phase)</b><span class="num">5</span><span>전진 · 함 확인 · 수거 · 탐색 · 복귀</span></div>
    <div><b>하위 SM 상태</b><span class="num"><s>8</s> → 11</span><span>CLEAR_PATH · BIN_CHECK · EXPLORE</span></div>
    <div><b>task</b><span class="num"><s>4</s> → 6</span><span>BIN_VIEW · HOME</span></div>
    <div><b>물체 상태</b><span class="num"><s>5</s> → 8</span><span>MISSING · CLEARING · RELOCATED</span></div>
    <div><b>새 전이</b><span class="num">19</span><span>N1–N19, 기존 행 6곳 수정</span></div>
    <div><b>결정</b><span class="num">12 + 2</span><span>미정 2: D16 팔 자세, D20 태그 값</span></div>
  </div>
  <nav>
    <a href="#f-phase">단계 흐름</a><a href="#f-map">운영 단계 대응</a><a href="#f-flow">상태 흐름도</a><a href="#f-states">상태 목록</a><a href="#f-trans">전이표</a>
    <a href="#f-obj">물체 · 함 상태</a><a href="#f-done">종료 조건</a><a href="#f-cfg">설정 형식</a><a href="#f-iface">인터페이스</a><a href="#f-dec">결정 사항</a><a href="#f-next">다음 순서</a>
  </nav>
</section>

<section class="panel" id="f-phase">
  <h2>1. 미션 단계 흐름</h2>
  <p class="lead">미션 단계(phase)는 상태가 아니라 상태 기계 context의 값입니다. 같은 주행 · 집기 · 놓기 상태를 단계마다 다시 쓰고, 다음 목표를 고를 때 단계를 봅니다. 초록은 새로 생기는 단계입니다.</p>
  <div class="chart">{chart_phase}</div>
</section>

<section class="panel" id="f-map">
  <h2>2. 운영 단계 → 상태 기계</h2>
  <p class="lead">팀 운영안의 9단계가 상태 기계의 어디에 해당하는지입니다.</p>
  {f_map}
</section>

<section class="panel" id="f-flow">
  <h2>3. 상태 흐름도</h2>
  <p class="lead">단계별로 묶었습니다. 같은 상태가 task에 따라 여러 번 나옵니다. 경로 실패 · 막힘 · 집기 실패 같은 기존 처리(P · K · C · L 행)는 그림에서 뺐습니다.</p>
  <div class="legend"><span><i style="background:{F_SAME};border-color:#5b6b7b"></i>기존 그대로</span><span><i style="background:{F_CHG};border-color:{AMBER}"></i>기존 상태, 새 task · 역할</span><span><i style="background:{F_ADD};border-color:{GREEN}"></i>새 상태</span><span><em style="border-color:{GRAY};border-top-style:dashed"></em>재시도 · 돌아가기</span><span><em style="border-color:{RED};border-top-style:dashed"></em>FAULT로</span></div>
  <div class="chart">{chart_flow}</div>
</section>

<section class="panel" id="f-states">
  <h2>4. 상태 목록</h2>
  {f_states}
</section>

<section class="panel" id="f-trans">
  <h2>5. 전이표</h2>
  <p class="lead">새 전이 N1–N19와, 기존 행 가운데 바뀌는 것입니다. 모듈 시간 초과 · 오류는 기존 규칙(설계 9.2.2)을 따릅니다.</p>
  {f_trans}
</section>

<section class="panel" id="f-obj">
  <h2>6. 물체 상태와 함 상태</h2>
  <h3>물체 (종류별 1개)</h3>
  <div class="chart">{chart_obj}</div>
  {f_obj}
  <h3>함 (3개)</h3>
  <div class="chart">{chart_bin}</div>
  {f_bin}
</section>

<section class="panel" id="f-done">
  <h2>7. 종료 조건</h2>
  {f_done}
</section>

<section class="panel" id="f-cfg">
  <h2>8. 설정 형식</h2>
  <p class="lead"><code>logicat_mission/config/mission.yaml</code>의 <code>planning_master</code>에 넣을 값입니다. ROS 파라미터는 목록 속 사전을 받지 못하고 빈 목록 <code>[]</code>은 타입이 없어 노드가 뜨지 않으므로, 지금 <code>bin_classes</code> · <code>bin_poses</code>처럼 같은 순서의 목록 두 개로 둡니다. "(미정)"은 실험이나 팀 결정으로 채웁니다. 읽는 코드가 생기는 단계(2–4단계)에서 <code>mission.yaml</code>에 넣습니다.</p>
  <pre>{cfg_yaml}</pre>
</section>

<section class="panel" id="f-iface">
  <h2>9. 인터페이스</h2>
  {f_iface}
  <h3>CLEAR_PATH가 부를 action (<code>logicat_interfaces/action/RelocateObject.action</code>)</h3>
  <pre>{relocate_action}</pre>
  <h3>새 이벤트</h3>
  {f_events}
  <h3>새 FAULT 코드</h3>
  {f_codes}
</section>

<section class="panel" id="f-dec">
  <h2>10. 결정 사항</h2>
  <p class="lead">"결정 12-04"는 이번에 정한 것, "운영안"은 팀 운영안(<code>mission-bin-first-plan.md</code>)에 이미 답이 있던 것, "제안 채택"은 제안을 그대로 쓰기로 한 것입니다.</p>
  {f_dec}
</section>

<section class="panel" id="f-next">
  <h2>11. 다음 순서</h2>
  {f_next}
</section>
</div>
<footer>탭 1 기준: logicat_mission 코드 (planning/state-machine efc6c68). 탭 2: 1단계 확정안(12-04), 운영안 docs/mission-bin-first-plan.md. 기존 문서 state-machine-and-narration.md, state-machine-design.md, state-machine-transitions.html은 고치지 않았습니다.</footer>'''


page = f'''<!doctype html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="description" content="LogiCat 상태 기계: 기존 계획과 현재 코드의 차이, 새 미션 운영안(Mission Flow) 1단계 설계안">
<title>LogiCat 상태 기계: 변경점 · Mission Flow</title>
<style>
:root{{color-scheme:light;--ink:#17212b;--muted:#586777;--line:#d9e1e8;--paper:#fff;--canvas:#f3f6f8;--blue:#1458a6;--pale:#eaf2fb;--green:#176b50;--amber:#8a5a00;--red:#a22b32}}
*{{box-sizing:border-box}}body{{margin:0;background:var(--canvas);color:var(--ink);font:15px/1.58 system-ui,-apple-system,"Segoe UI",{FONT_CSS}}}
header{{background:#142c45;color:#fff;padding:36px max(24px,calc((100% - 1280px)/2)) 28px}}header p{{color:#d6e2ee;max-width:900px;margin:8px 0 0}}
h1{{font-size:clamp(26px,4vw,40px);line-height:1.2;margin:0}}h2{{font-size:23px;margin:0 0 6px}}h3{{font-size:17px;margin:18px 0 6px}}
main{{max-width:1280px;margin:24px auto;padding:0 20px 64px}}
.panel{{background:var(--paper);border:1px solid var(--line);border-radius:14px;box-shadow:0 2px 8px #152b3b0a;padding:20px 22px;margin-bottom:18px;scroll-margin-top:12px}}
.panel>p.lead{{color:var(--muted);margin:0 0 14px}}
.cards{{display:grid;grid-template-columns:repeat(auto-fit,minmax(200px,1fr));gap:12px}}
.cards div{{background:#f7f9fb;border:1px solid var(--line);border-radius:10px;padding:13px 15px}}
.cards b{{display:block;color:var(--muted);font-size:13px}}.cards .num{{font-size:26px;font-weight:700;color:var(--ink)}}.cards .num s{{color:#9aa7b4;font-weight:400;font-size:20px}}
.cards span{{display:block;font-size:13px;color:var(--muted)}}
nav{{display:flex;flex-wrap:wrap;gap:8px;margin:14px 0 0}}nav a{{color:var(--blue);text-decoration:none;background:#fff;border:1px solid var(--line);border-radius:999px;padding:5px 11px;font-size:13px}}nav a:hover{{background:var(--pale)}}
.legend{{display:flex;flex-wrap:wrap;gap:14px;font-size:13px;color:var(--muted);margin:6px 0 12px}}.legend i{{display:inline-block;width:14px;height:14px;border-radius:4px;vertical-align:-2px;margin-right:5px;border:1.5px solid}}
.legend em{{display:inline-block;width:26px;border-top:2px solid;vertical-align:4px;margin-right:5px}}
.chart{{overflow-x:auto;text-align:center;padding:6px 0}}
.table-wrap{{overflow-x:auto}}table{{border-collapse:collapse;width:100%;min-width:760px}}
th,td{{text-align:left;vertical-align:top;padding:9px 11px;border-bottom:1px solid #e7edf1}}th{{font-size:12px;color:#425365;background:#fbfcfd}}
tbody tr:hover{{background:#f8fbff}}td:first-child{{font-weight:700;white-space:nowrap}}
code{{font-family:ui-monospace,SFMono-Regular,Consolas,monospace;font-size:.88em;background:#edf2f6;border-radius:4px;padding:1px 4px;overflow-wrap:anywhere}}
.tag{{display:inline-block;padding:1px 8px;border-radius:999px;font-size:12px;font-weight:600;white-space:nowrap}}
.tag.same{{background:#eef1f4;color:#4b5866}}.tag.chg{{background:#fff4dc;color:var(--amber)}}.tag.add{{background:#e3f4ec;color:var(--green)}}.tag.warn{{background:#fdecec;color:var(--red)}}
table.matrix{{min-width:900px;table-layout:fixed}}table.matrix th{{text-align:center;font-size:11.5px}}table.matrix tbody th{{text-align:left;font-size:12px;white-space:nowrap}}
td.mx{{text-align:center;font-weight:600;font-size:12.5px;border:1px solid #fff}}td.mx.empty{{background:#fafbfc}}
td.mx.go{{background:#dfeaf8;color:#0f3f78}}td.mx.self{{background:#eceff3;color:#3d4954}}td.mx.fault{{background:#fbe1e1;color:#7d1f25}}td.mx.global{{background:#f2f4f6;color:#6b7783;font-weight:500}}
.note{{border-left:4px solid #d79b20;background:#fff9e9;padding:11px 15px;border-radius:0 8px 8px 0;margin:12px 0 0}}
ul.src{{margin:8px 0 0;padding-left:20px;color:#d6e2ee;font-size:14px}}ul.src code{{background:#ffffff1f;color:#fff}}
table.reasons td:first-child{{white-space:normal;width:230px}}table.reasons td:last-child{{white-space:nowrap;color:var(--muted);font-size:13px;width:170px}}b.grp{{color:var(--blue)}}
.tabs{{display:flex;gap:6px;margin:22px 0 -28px;flex-wrap:wrap}}.tabs button{{font:inherit;font-size:15px;font-weight:600;border:0;border-radius:10px 10px 0 0;padding:11px 18px;cursor:pointer;background:#ffffff26;color:#d6e2ee}}.tabs button:hover{{background:#ffffff3a}}.tabs button[aria-selected=true]{{background:var(--canvas);color:var(--ink)}}.tabs button:focus-visible{{outline:3px solid #8cc4ff;outline-offset:2px}}
ul.srclist{{margin:0 0 14px;padding-left:20px;color:var(--muted);font-size:14px}}
pre{{background:#0f1f2e;color:#e6edf3;padding:14px 16px;border-radius:10px;overflow-x:auto;font:13px/1.55 D2Coding,NanumGothicCoding,ui-monospace,SFMono-Regular,Consolas,"Noto Sans Mono CJK KR",monospace;margin:6px 0 0}}
tr.grp td{{background:#f4f8fc}}table.trans td:nth-child(2){{width:170px}}table.trans td:last-child{{width:160px}}
footer{{color:var(--muted);font-size:13px;padding:14px 4px}}
@media print{{body{{background:#fff}}header{{background:#fff;color:#000;border-bottom:2px solid #222}}header p,ul.src{{color:#333}}nav,.tabs{{display:none}}.tabpanel[hidden]{{display:block!important}}.panel{{box-shadow:none;break-inside:avoid}}}}
</style>
</head>
<body>
<header>
  <h1>LogiCat 상태 기계</h1>
  <p>탭 1은 처음 계획과 지금 <code style="background:#ffffff1f;color:#fff">logicat_mission</code> 구현의 차이, 탭 2는 새 미션 운영안(함 먼저)의 상태 흐름(1단계 확정안)입니다. 작성일 2026-12-04.</p>
  <div class="tabs" role="tablist" aria-label="문서 탭">
    <button type="button" role="tab" id="t-current" aria-controls="tab-current" aria-selected="true">현재 구현 · 변경점</button>
    <button type="button" role="tab" id="t-flow" aria-controls="tab-flow" aria-selected="false" tabindex="-1">Mission Flow (새 운영안)</button>
  </div>
</header>
<main>
<div class="tabpanel" id="tab-current" role="tabpanel" aria-labelledby="t-current">
<section class="panel">
  <p class="lead">팀 화이트보드에서 정한 상태와 실제로 만든 상태 기계를 비교합니다. 기존 문서는 고치지 않고 차이만 모았습니다.</p>
  <ul class="srclist">
    <li>기존 계획: <code>docs/state-machine-and-narration.md</code> 1절 (화이트보드, 12-03)</li>
    <li>기존 전이표: <code>docs/state-machine-transitions.html</code> (12-03 19:48, 설계 9절 기준)</li>
    <li>현재 구현: <code>logicat_mission</code> (<code>planning/state-machine</code> efc6c68 = main f1f4392). 전이 코드 <code>src/state/mission_state_machine.cpp</code></li>
  </ul>
  <div class="cards">
    <div><b>하위 SM 상태</b><span class="num"><s>6</s> → 8</span><span>WAIT · DONE 추가</span></div>
    <div><b>상위 SM 상태</b><span class="num">3</span><span>IDLE · RUN · FAULT 그대로</span></div>
    <div><b>주행 목적 · 모드</b><span class="num"><s>0</s> → 4 · 3</span><span>task 4종, 주행 모드 3종</span></div>
    <div><b>FAULT 코드</b><span class="num"><s>13</s> → 18</span><span>H05 · H06 · H07 · F12 · F90</span></div>
    <div><b>모듈</b><span class="num"><s>5</s> → 10</span><span>target_planner 등 5개 추가</span></div>
    <div><b>전이 행</b><span class="num">60 + 7</span><span>하위 60행, 상위 H1–H7</span></div>
  </div>
  <nav>
    <a href="#map">상태 대응</a><a href="#order">미션 순서</a><a href="#changes">변경 사항 표</a><a href="#reasons">바꾼 이유</a><a href="#mission">현재 하위 SM</a>
    <a href="#matrix">전이 행렬</a><a href="#hw">현재 상위 SM</a><a href="#states">상태별 동작</a><a href="#faults">FAULT 코드</a>
    <a href="#lines">상태 줄</a><a href="#htmldiff">기존 전이표와 다른 행</a><a href="#todo">남은 일</a>
  </nav>
</section>

<section class="panel" id="map">
  <h2>1. 상태 대응: 기존 계획 ↔ 현재</h2>
  <p class="lead">왼쪽은 화이트보드 상태, 오른쪽은 코드의 상태입니다. 같은 줄끼리 대응합니다.</p>
  <div class="legend"><span><i style="background:{F_SAME};border-color:#5b6b7b"></i>그대로</span><span><i style="background:{F_CHG};border-color:{AMBER}"></i>이름은 같고 내용이 바뀜</span><span><i style="background:{F_ADD};border-color:{GREEN}"></i>새로 생김</span></div>
  <div class="chart">{chart_map}</div>
</section>

<section class="panel" id="order">
  <h2>2. 미션 순서</h2>
  <p class="lead">계획은 경로부터 시작합니다. 하지만 물체 위치를 모르면 경로를 정할 수 없습니다. 그래서 지금은 먼저 찾고 나서 갑니다. 집기·놓기 뒤에는 후진이 들어갑니다. 초록 칸이 계획에 없던 단계입니다.</p>
  <div class="chart">{chart_order}</div>
  <div class="note">물체 3개 전체(단위 시험 <code>full_run_three_objects</code>): W3 → [S1 → P1 → K2 → C7 → K5 → P1 → K3 → L3 → K5] × 2 → [S1 → P1 → K2 → C7 → K5 → P1 → K3 → L4 → K5] → DONE</div>
</section>

<section class="panel" id="changes">
  <h2>3. 변경 사항</h2>
  <p class="lead">세 단계를 나란히 놓았습니다. "–"는 그 문서가 다루지 않은 항목입니다.</p>
  {changes}
</section>

<section class="panel" id="reasons">
  <h2>3-1. 항목별로 바꾼 이유</h2>
  <p class="lead">3절과 같은 항목 순서입니다. 근거의 "설계 N절"은 <code>state-machine-design.md</code>, "D번호"는 그 문서 9.7절의 정책 결정입니다. 근거를 찾지 못한 곳은 {NOREC}, 기록은 없지만 짐작한 곳은 {GUESS}로 표시했습니다.</p>
  {reasons}
  <h3>세부 결정의 이유</h3>
  <p class="lead">숫자 · 정책 · 코드별 처리 같은 세부 결정입니다.</p>
  {details}
</section>

<section class="panel" id="mission">
  <h2>4. 현재 하위 SM (Mission) 상태도</h2>
  <p class="lead">같은 두 상태 사이의 전이는 한 화살표에 모았습니다. 글자는 전이 행 ID입니다(자세한 조건은 설계 문서 9절).</p>
  <div class="legend"><span><em style="border-color:{BLUE}"></em>정상 흐름</span><span><em style="border-color:{GRAY};border-top-style:dashed"></em>재시도 · 건너뜀</span><span><em style="border-color:{RED};border-top-style:dashed"></em>FAULT로</span><span><em style="border-color:{GREEN}"></em>복구</span><span><em style="border-color:#586777;border-top-style:dotted"></em>공통 (G1)</span></div>
  <h3>4-1. 정상 흐름과 재시도 · 건너뜀</h3>
  <div class="chart">{chart_mission}</div>
  <h3>4-2. FAULT로 가는 길과 복구</h3>
  <p class="lead">R1: F 코드이고 미션 중 고장 3회 이내. R2: H 코드, F30, 4번째 고장. 상위 SM이 FAULT가 되면 하위 SM은 G1로 WAIT에 가서 기다립니다. 사람이 원인을 없애고 <code>/hw/reset</code> → <code>/hw/start</code>를 보내면 W1–W3로 이어서 합니다. 어느 상태에서든 <code>/mission/reset</code>(G3)은 context를 지우고 WAIT로 갑니다.</p>
  <div class="chart">{chart_fault}</div>
</section>

<section class="panel" id="matrix">
  <h2>5. 전이 행렬</h2>
  <p class="lead">지금 상태(행)에서 다음 상태(열)로 가는 전이 행 ID를 모두 적었습니다. 빈칸은 갈 수 없는 경로입니다. 한 행이 가드에 따라 여러 칸에 나오기도 합니다(예: K5는 후진 뒤 할 일에 따라 PATH_PLANNING, SEARCH, DONE).</p>
  {matrix}
</section>

<section class="panel" id="hw">
  <h2>6. 현재 상위 SM (Hardware) 상태도</h2>
  <p class="lead">상태는 계획과 같습니다. 감시 항목과 래치, 서비스 세 개가 생겼습니다. FAULT에 들어가면 모든 action을 취소하고 바퀴 컨트롤러를 끕니다. 팔 토크는 유지합니다.</p>
  <div class="chart">{chart_hw}</div>
  <h3>감시 항목</h3>
  {table(["항목", "FAULT 조건", "코드", "언제 보나"], [
      ["토픽", "<code>/scan</code> · <code>/odom</code> · <code>/joint_states</code> 0.5 s 무수신", "H05", "항상"],
      ["컨트롤러", "필수 컨트롤러 4개 중 하나라도 active 아님", "H05", "항상"],
      ["배터리", "10 s 중앙값 &lt; 11.0 V (11.2 V 미만은 경고만)", "H04", "항상"],
      ["비상 정지", "<code>/estop</code> 수신", "H07", "항상, 리셋까지 유지"],
      ["위치 추정", "<code>map → odom</code> 0.5 s 넘게 오래됨, 또는 0.2 s 넘게 미래(시계 차)", "H06", "시작할 때와 RUN"],
      ["손목 카메라", "미션이 SEARCH · PICK · PLACE일 때 1 s 무수신", "H03", "RUN. <b>지금 꺼짐</b>"],
      ["미션", "<code>/mission/state</code>가 FAULT이고 <code>recoverable = false</code>", "미션의 코드", "RUN"],
  ])}
</section>

<section class="panel" id="states">
  <h2>7. 상태별 동작</h2>
  {states}
</section>

<section class="panel" id="faults">
  <h2>8. FAULT 코드: 기존 계획과 현재</h2>
  <p class="lead">계획에서는 F 코드를 Planning Master가 보고하고, 하위 SM이 재시도할지 상위로 올릴지 정한다고만 했습니다. 지금은 <b>F 코드 대부분이 FAULT 상태를 거치지 않고</b> 다른 전이로 처리됩니다. FAULT 뒤에는 F 코드이고 미션 중 고장이 3회 이내면 복구해서 돌아옵니다(R1). H 코드, F30, 4번째 고장은 상위로 올립니다(R2).</p>
  {faults}
</section>

<section class="panel" id="lines">
  <h2>9. 상태 줄: 기존 계획과 현재</h2>
  <p class="lead">상태 문장(VLM 또는 템플릿)이 읽는 <code>MissionState.state_line</code>입니다. 상태 문장 실험에서 쓴 APPROACH · ERROR는 지금 상태 이름이 아닙니다(APPROACH → PATH_TRACKING의 mode, ERROR → FAULT).</p>
  {lines}
</section>

<section class="panel" id="htmldiff">
  <h2>10. 기존 전이표 HTML과 현재 코드가 다른 행</h2>
  <p class="lead">기존 전이표(<code>state-machine-transitions.html</code>)는 대부분 코드와 같습니다. 다른 곳만 모았습니다.</p>
  {html_diff}
</section>

<section class="panel" id="todo">
  <h2>11. 상태와 관련해 남은 일</h2>
  {todo}
</section>
{FLOW_TAB}
</main>
{TAB_SCRIPT}
</body>
</html>
'''
OUT.write_text(page, encoding="utf-8")
print(OUT, len(page))

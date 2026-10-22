"""run_isaac.sh mu 결과 (sim_check_mu*.json) 를 한 표로: 마찰값별 직진 거리, 회전 각도·각속도, 바퀴 토크.
실물에서 같은 동작 (바퀴 5 rad/s 직진 3 s, 좌 -4 / 우 +4 rad/s 제자리 회전 3 s) 을 하고 Present Current·회전 각도를 재서 가장 가까운 마찰값을 고름.
    python3 mu_summary.py   (시스템 python 으로 충분)"""
import glob
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
rows = []
for p in glob.glob(os.path.join(HERE, "sim_check_mu*.json")):
    d = json.load(open(p, encoding="utf-8"))
    rows.append((d["mu"], d["forward"]["forward_m"], d["forward"]["wheel_effort_nm"], d["turn"]["heading_change_deg"],
                 d["turn"]["yaw_rate_end_deg_s"], d["turn"]["wheel_effort_nm"], d["turn"]["wheel_speed"], d["ok"]))
rows.sort()
lines = ["마찰 μ | 직진 3 s (m) | 직진 바퀴 토크 (N·m) | 회전 3 s (°) | 끝 요 각속도 (°/s) | 회전 바퀴 토크 (N·m) | 회전 바퀴 속도 (rad/s) | 확인",
         "---|---|---|---|---|---|---|---"]
for r in rows:
    lines.append(f"{r[0]:g} | {r[1]:.3f} | {r[2]:.3f} | {r[3]:.1f} | {r[4]:.1f} | {r[5]:.3f} | {r[6]:.2f} | {'통과' if r[7] else '확인'}")
txt = "\n".join(lines)
print(txt)
open(os.path.join(HERE, "mu_summary.md"), "w", encoding="utf-8").write(
    "# 바닥 마찰 값별 비교 (sim_check.py --mu)\n\n" + txt + "\n\n바퀴 토크 = 구동기 추정값 (감쇠 x 속도 오차, 한계 3 N·m), 각 동작 뒤 절반 평균. "
    "실물 XM430 Present Current (단위 2.69 mA) 는 토크와 거의 비례 (W210 정지 토크 3.0 N·m @ 2.3 A 근처).\n")

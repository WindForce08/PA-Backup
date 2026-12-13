# 상태(state)별 행동 시험 체크리스트 — 2026-12-10

✅ 시험 끝 · 🟡 일부만 · ⬜ 아직

- 근거: `logicat_interfaces/msg/MissionState.msg`·`HwState.msg`, `logicat_mission/src/planning/README.md`, `src/tasks/README.md`
- 지금까지는 상태기계(mission_node)를 거치지 않았다. control_master에 상태가 보내는 명령을 직접 보내서, **행동 단위로** 확인했다(`behavior_test.py`).
- 3번(11:3x)은 control_master 기본 empty_margin 0.002로 다시 띄움 (지금도 이 설정)
- 시험 조건(10:43–10:5x): 박스 위·바퀴 뜸, 물체 없음, `gripper.empty_margin -0.01`(빈 그리퍼 = 잡음), odom 기준, collision_monitor 없음, 0.08 m/s

## 하드웨어 상태 (hardware_state_machine, `/hw/state`)

| 상태 | 하는 일 | 시험 |
|---|---|---|
| IDLE | 센서·컨트롤러 감시, `/hw/start` 기다림 | ✅ 경고 없음, 배터리 12.02 V. map→odom 없으면 `/hw/start` 거절 'no map -> odom yet' |
| RUN | 미션 진행 허용. 센서 끊김·배터리·위치 추정 감시 | ✅ 시험용 map→odom(PC, 제자리)으로 진입, 60 s 동안 잘못된 고장 없음 (Wi-Fi 감시 0.5 s 기준), `/hw/stop` → IDLE |
| FAULT | H01–H07. 주행 컨트롤러 끄고 팔·그리퍼·/detect 취소, `/hw/reset`까지 유지 | ✅ IDLE·RUN에서 `/estop` → H07, diff_drive_controller inactive (팔·그리퍼 active 유지), `/hw/reset` → IDLE·diff_drive active. H03–H06 실제 유발은 ⬜ |

## 미션 상태 (planning_master, `/mission/state`)

### WAIT ✅ (12:4x, real.launch.py 미션 전체·control·detect는 따로)
- HW가 RUN이 되기를 기다린다. 로봇은 움직이지 않는다.
- 확인: 15 s 동안 팔·바퀴 명령 0개. WAIT 중 /estop → HW FAULT(H07)여도 미션은 WAIT 그대로(G1은 WAIT·DONE에서 무시), 명령 0개. /hw/reset → IDLE, 미션 WAIT. objects_goal 1, viewpoint 2, bin 0(maze_20261210).
- 12:40 /hw/start (시험용 map→odom, 지도·함 위치 없음): W3 → S11 PATH_PLANNING (search.scan_at_stops 기본 false라 SEARCH 안 거침) → P4 길 없음 → S14 F30 '함 태그 못 읽음' → FAULT R2 복구 불가 → HW H5 FAULT → **G1 → WAIT** → /hw/reset IDLE. 3 s 안에 끝, 바퀴 명령 0, 팔은 FAULT 진입 때 POSE drive 1번 (SUCCEEDED).
- 남음: SEARCH·주행 중 /estop 으로 G1 (요청 취소) — 지도 필요

### SEARCH ✅ (11:5x, 박스 위라 검출 내용은 미로에서 다시)
| 행동 | 명령 | 시험 |
|---|---|---|
| 관측 자세 | ArmGoal POSE observe | ✅ 1.1 s |
| joint1 돌리며 훑기 (−60, −30, 0, 30, 60°, K1은 −15, 0, 15°) | ArmGoal POSE observe + joint1 | ✅ 오차 0.2° 안. **실제 도착은 "성공" 보고보다 0.3–0.4 s 늦음** → settle 0.5 s면 여유 0.1–0.2 s뿐 (0.8–1.0 s 권장) |
| 단계마다 `/detect` (물체, 함 찾을 때는 태그도) | Detect | ✅ 11:5x **0.5–1.1 s** (reliable 구독 + color jpeg_quality 60). 전에는 13–60 s 이상: color 98 KB(품질 95)가 Wi-Fi(약 11 Mbit/s)를 다 써서 깊이 0장. 박스 위라 F12·검출은 의미 없음 |
| 끝나면 주행 자세 | ArmGoal POSE drive | ✅ 3.4 s |

### PATH_PLANNING 🟡
| 행동 | 명령 | 시험 |
|---|---|---|
| 목표 자세·경로 계산 (격자 + 8방향 A*) | 계산만 | ⬜ (지도 필요) |
| 빼내기 회전 (`unstick`, 넓은 쪽으로 0.6 rad) | TrackGoal SPIN | ✅ SPIN ±90° |

### PATH_TRACKING 🟡
| 행동 | 명령 | 시험 |
|---|---|---|
| 경로 따라가기 NORMAL | TrackGoal NORMAL | ✅ 0.30 m 경로 |
| 물체·함 앞 마지막 구간 APPROACH (0.04 m/s, 2 cm) | NORMAL + approach_distance | ✅ 끝 0.10 m, 1.5 cm 못 미침 |
| 뒤로 경로 따라가기 | TrackGoal REVERSE | ✅ 0.20 m 경로 → −187 mm (허용 20 mm 안), 옆 0, 방향 −0.2°, 4.3 s |
| 곧게 이동 / 바닥에 놓은 뒤 후진 0.20 m (RETREAT) | TrackGoal STRAIGHT ± | ✅ +0.20, −0.10 |
| 제자리 회전 | TrackGoal SPIN | ✅ +90.4°, 잔여 0.9° |
| 멈춤 (막힘·재검사·취소) | TrackGoal STOP | ✅ 0.06 m/s 주행 중: 앞 목표 CANCELED, STOP SUCCEEDED, /cmd_vel 즉시 0, 속도 0까지 0.69 s·8 mm |
| 주행 중 새 목표로 바꾸기 | 새 TrackGoal | ✅ STRAIGHT → SPIN +45°: 앞 목표 CANCELED 'replaced', 새 목표 +44.0° |
| 운반 중 그리퍼 빠짐 감지 (G2) | 그리퍼 값 감시 | 🟡 판정만 (12:4x, 손으로 캔): 캔 잡음 +0.0046 m (빈 것 기준 −0.0010, 여유 5.6 mm), 빼자 바로 −0.0024 → 0.5 s 뒤 G2. /joint_states 최대 끊김 0.26 s. 미션 안에서 G2 처리(떨어진 곳 찾기)는 ⬜ |

### PICK 🟡
| 행동 | 명령 | 시험 |
|---|---|---|
| 차체 멈춤 기다림 (odom) | – | ⬜ |
| 관측 자세 + `/detect` 다시 관측, 집기 가능 검사 | ArmGoal POSE observe, Detect | 🟡 자세만 |
| 집기: 열기 → 접근 → 내려가기 → 닫기 → 확인 → 들기 → 다시 확인 | ArmGoal PICK | ✅ 7.8 s (빈 그리퍼 = 잡음) |
| 못 잡음 F21 / 못 닿음 F20 | ArmGoal PICK 실패 | ✅ F20 즉시·팔 안 움직임 / F21 7.9 s. **단 닫은 직후 검사(check)는 통과하고, 들어 올린 뒤 verify에서 'lost while lifting'으로 잡힘** (닫힘 −0.0030) |
| 운반 자세 | ArmGoal POSE carry | ✅ 1.9 s |

### PLACE 🟡
| 행동 | 명령 | 시험 |
|---|---|---|
| 함 태그 보기 자세 | ArmGoal POSE bin_look | ✅ 1.1 s (carry와 같은 값) |
| 함 태그 읽기 (/detect detect_bins, 품질 60, tag_size 0.048) | Detect | ✅ 12:23 손으로 보임: 30·31·32 0.68–1.16 m, conf 1.00, 0.3–0.8 s. 0.68 m보다 가까운 거리는 안 봄 |
| 빈 그리퍼면 F22 / 함 종류 안 맞으면 ClassMismatch | 판단 | ✅ F22 즉시·팔 안 움직임 (닫힌 빈 그리퍼). **열린 빈 그리퍼는 '잡음'으로 봐서 PLACE가 끝까지 감** (위치만 봄). ClassMismatch ⬜ (상태기계) |
| 함에 놓기: 접근 → 내려가기 → 놓기 → 빼기 | ArmGoal PLACE bin_* | ✅ 6.1 s (높이 0.25 m 미검증) |
| 바닥에 놓기 (X1 옮겨 놓기) | ArmGoal PLACE floor | ✅ 6.3 s |
| 놓은 뒤 주행 자세 | ArmGoal POSE drive | ✅ 3.5 s |
| 못 놓음 F30 | ArmGoal PLACE 실패 | ✅ x 0.60 → F30 즉시, 팔 안 움직임 |

### FAULT 🟡 (12:40 F30 복구 불가: 팔 주행 자세로 1번, HW FAULT H5로 넘김 확인. 복구 R1 경로는 ⬜)
- 모든 요청 취소(차체 정지). 들고 있으면 운반 자세, 아니면 주행 자세로 팔을 옮긴다.
- `/estop`이면 control도 바로 멈춘다(CANCELED). → ✅ control 쪽만 (12-10 11:2x): 회전 중 CANCELED 'estop', /cmd_vel 즉시 0, 0.59 s·6.4° 뒤 정지 / 팔 이동 중 CANCELED, 그 뒤 0.6°만 더 감. 상태기계 FAULT 동작은 ⬜

### DONE 🟡
- 시작 자리로 돌아온 뒤(TASK_HOME) 팔을 주행 자세로 → ✅(POSE drive). 돌아오기 주행은 ⬜.

## 아직 안 한 것 중 다음 후보
1. SEARCH 훑기: joint1 −60…60° + `/detect` (로봇 안 움직임, 팔만)
2. ~~주행 중 STOP·`/estop`, REVERSE~~ ✅ (stop_test.py, A–E 통과)
3. ~~PICK·PLACE 실패 경로: 기본 `empty_margin`으로 F21·F22~~ ✅ (fail_test.py, F20·F21·F22·F30)
4. ~~HW 상태: `real.launch.py hardware_only:=true`로 IDLE·RUN·FAULT, `/estop`·`/hw/reset`~~ ✅ (hw_test.sh)

## 미로 전 확인 (14:0x, 배터리 교체 뒤, 박스 위)
- control_master 미로 기본 설정 + Pi 위치 추정(map·AMCL·collision_monitor): 명령 경로 ✅ (smoothed → collision_monitor → /cmd_vel 0.04–0.06 s, 속도 같음), map→base_footprint ✅.
- 박스 위 한계: SPIN 은 IMU 회전이라 끝나지 않음, NORMAL 짧은 경로는 끝 허용 0.25 m 로 바로 끝남 → 미로 바닥에서 다시.

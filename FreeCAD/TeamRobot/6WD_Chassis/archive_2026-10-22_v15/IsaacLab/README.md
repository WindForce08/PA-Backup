# TeamRobot - Isaac Sim 6.1 / Isaac Lab 3.0

`../URDF/teamrobot.urdf` (6WD 로버 + RM-X52 + 손목 롤) 를 Isaac Sim 으로 불러와 시뮬레이션하고 Isaac Lab 으로 학습합니다.
이 PC 에 이미 설치된 **`~/pa-course/IsaacLab-6.1` (Isaac Lab 3.0.0 + Isaac Sim 6.1.0, `.venv`)** 를 그대로 쓰고, 새로 설치하지 않습니다.
모두 **창 없이 (헤드리스), 저사양 (RTX 5060 Laptop 8 GB)** 기본값입니다.

![Isaac Sim 렌더: 가만히 / 직진 / 제자리 회전 / 팔 움직임](img/sim_sheet.png)

**이 PC 에서 돌린 결과 (2026-10-22, 창 없이)**

| 항목 | 결과 |
|---|---|
| URDF -> USD (`convert`) | 통과, `usd/teamrobot/teamrobot.usda`. 관절 13, 링크 14 (link1 은 차체에 합쳐짐), 질량 4.739 kg |
| 가만히 2 s | 차체 높이 0.0563 m (URDF 와 같음, 6바퀴 접지), 기울기 0.04°, 팔 처짐 joint2 0.029 / joint3 0.025 rad (강성 40 에서 중력) |
| 직진 3 s (바퀴 5 rad/s) | 0.494 m (미끄럼 없으면 0.495), 0.163 m/s, 방향 변화 −0.01° |
| 제자리 회전 3 s (좌 −4 / 우 +4 rad/s) | 47.4 °/s (미끄럼 없는 값 55 °/s 의 86 %), 3 s 에 141°, 제자리에서 1.9 cm |
| 팔·롤·손가락 위치 명령 | 팔 오차 ≤ 0.035 rad, 손가락 닫힘 (−0.011) ±1 mm, 차체 기울기 0° |
| 주행 학습 `TeamRobot-Drive-Direct` (64 환경, PPO 300 반복) | **122 s**, 평균 보상 −1 → 37 (50 반복에 35), 에피소드 길이 341 → 219 스텝 (목표에 더 빨리 도착), GPU 메모리 2.8 / 8 GB |

- 바닥·로봇 마찰은 `../URDF/robot_params.json` 의 값 (지금 1.0, 미측정) 입니다.
- **감속기 반사 관성 (armature) 을 넣어야 제대로 돕니다.** 바퀴 자체 관성 (2.5e-5 kg·m²) 만 있으면 제자리 회전할 때 접촉 마찰에 바퀴 속도가 튀어서 거의 돌지 못했습니다 (μ 1.0 에서 3 s 에 5°).
  - 바퀴 0.005, 팔 0.01 kg·m² (모터 회전자 관성 x 감속비², 추정) 를 넣은 뒤로는 바퀴가 명령대로 돌고, 회전량이 마찰 0.5 ~ 1.0 에서 거의 같습니다 (2026-10-22 시험).

## 1. 실행

```bash
cd TeamRobot/IsaacLab
./run_isaac.sh convert            # URDF -> USD (usd/teamrobot/teamrobot.usda)
./run_isaac.sh check              # 물리 확인 (로봇 1대): 가만히·직진·제자리 회전·팔 -> sim_check.json
./run_isaac.sh check --image      # + 장면 그림 img/sim_*.png (카메라 렌더링, VRAM 더 씀)
./run_isaac.sh train 64 300       # 주행 과제 PPO 학습 (환경 64, 반복 300) -> logs/rsl_rl/teamrobot_drive/<시각>/
./run_isaac.sh play 4             # 최근 체크포인트 재생 (창 없이)
```

- 다른 Isaac Lab 폴더: `ISAACLAB_DIR=/경로 ./run_isaac.sh ...`
- Isaac Lab 3.0 에는 `--headless` 옵션이 없습니다. `--viz` 를 주지 않거나 `HEADLESS=1` (실행기가 설정) 이면 창 없이 돕니다. 화면을 보려면 `train.py ... --viz kit`.
- 8 GB GPU: 환경 수는 64 부터 시작해 `nvidia-smi` 로 메모리를 보며 늘리세요. 카메라를 쓰는 과제는 환경 수를 크게 줄여야 합니다.
- URDF 를 다시 만들면 `convert` 를 다시 실행하세요 (USD 는 자동으로 갱신되지 않음. `convert` 는 이전 `usd/teamrobot*` 를 지우고 다시 만듦).

## 2. 파일

| 파일 | 내용 |
|---|---|
| `teamrobot_isaac/robot_cfg.py` | `TEAMROBOT_CFG` (ArticulationCfg): USD 경로, 시작 높이, 구동기 (바퀴 속도 제어, 팔·롤·손가락 위치 제어), 관절 이름 묶음, 바닥 재질 `FLOOR_MATERIAL`. 게인·armature·마찰은 `../URDF/robot_params.json` 에서 읽음 |
| `teamrobot_isaac/drive_env_cfg.py`, `drive_env.py` | 예제 과제 `TeamRobot-Drive-Direct`: 무작위 목표점 (1 ~ 2.5 m) 까지 6륜 스키드 조향 주행. 행동 2 (좌·우 바퀴 속도), 관측 11 |
| `teamrobot_isaac/agents/rsl_rl_ppo_cfg.py` | RSL-RL PPO (MLP 64x64) |
| `teamrobot_isaac/__init__.py` | gym 등록 (`import teamrobot_isaac`) |
| `convert_urdf.py` | Isaac Lab `UrdfConverter` (Isaac Sim URDF 가져오기 3.0): 이동 로봇 (차체 고정 안 함), 고정 관절 합침, 자기 충돌 끔 |
| `sim_check.py` | 물리 확인 스크립트 |
| `train.py`, `play.py` | 과제 등록 후 Isaac Lab 3.0 의 RSL-RL 학습·재생 진입점을 그대로 호출 |
| `run_isaac.sh` | 위 실행 묶음 |

## 3. 구동기 (조정 대상, 값은 `../URDF/robot_params.json`)

| 묶음 | 관절 | 제어 | 강성 / 감쇠 | armature | 토크·속도 한계 |
|---|---|---|---|---|---|
| wheels | `wheel_.*_joint` | 속도 | 0 / 1.0 | 0.005 | 3.0 N·m, 8.06 rad/s (XM430-W210-T, 12 V) |
| arm | `joint[1-4]`, `wrist_roll_joint` | 위치 | 40 / 1.0 | 0.01 | 4.1 N·m, 4.8 rad/s (XM430-W350-T, ROBOTIS URDF 속도) |
| fingers | `gripper_.*_joint` | 위치 | 400 / 10 | 0 | 20 N, 0.05 m/s |

- 관절 이름은 ROBOTIS OpenMANIPULATOR-X 와 같습니다 (`joint1`~`joint4`, `gripper_left_joint`, `gripper_right_joint`) + `wrist_roll_joint`.
- 손가락은 −0.011 (닫힘, 패드 간격 약 20 mm) ~ 0.02 (열림). 두 관절에 같은 명령을 주세요 (mimic 없음).
- 실물 DYNAMIXEL 의 PID·백래시·토크-속도 곡선과 다르므로, 실기 주행·팔 응답을 재서 맞추는 것 (시스템 식별) 이 다음 단계입니다.

## 4. 새 과제 만들기

`drive_env.py` 를 바탕으로 장면 (퍽, 컵, 신호등, 마커), 관측, 보상을 바꿔 새 파일로 만들고 `__init__.py` 에 `gym.register` 를 하나 더 넣으면 `train.py --task <새 이름>` 으로 학습됩니다. 센서 위치 (집게 카메라, D435, TFmini) 는 `../URDF/urdf_report.json` 의 `sensors` 에 부모 링크 기준으로 있습니다 (USD 에서는 고정 링크가 부모에 합쳐지므로 Isaac Lab 카메라 설정의 offset 으로 넣음).

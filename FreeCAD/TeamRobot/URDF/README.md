# TeamRobot URDF (6WD 로버 + RM-X52 + 손목 롤)

`../6WD_Chassis` FreeCAD 모델에서 자동으로 만든 URDF 입니다. Isaac Sim 6.1 / Isaac Lab 3.0 (`../IsaacLab`) 과 ROS 2 에서 씁니다.

![Isaac Sim 렌더 (sim_check --image): 가만히 / 직진 / 제자리 회전 / 팔](../IsaacLab/img/sim_sheet.png)

**요약 (2026-10-22 확정판: RealSense D435 팀원 브래킷 + LDS-03 x2 까지)**
- 몸체 15개: base_link, 바퀴 6, 팔 link1~link5, gripper_link (손목 롤 + 집게), 손가락 2
- 고정 기준 좌표 13개: 지면, 집게 끝, IMU 2, 집게 카메라, D435 2 (35° 아래), **LDS-03 2 (뒤집음)**, TFmini (+ 카메라 광학 좌표 3)
- 움직이는 관절 13 (바퀴 6, 팔 4, 손목 롤 1, 손가락 2) + 고정 관절. 충돌 상자·원통 292개, 겉모양 STL 56개. 질량 합 **4.915 kg**
- `check_urdf` 통과. Isaac Sim 6.1 에서 USD 변환·물리 확인·주행 학습 통과 (`../IsaacLab`).
- 실측하면 `robot_params.json` 만 고치고 다시 만들면 됩니다 (5절).

## 1. 만드는 순서

```bash
cd TeamRobot/6WD_Chassis && ./run_build.sh     # 차체 모델 + urdf_source.json (링크·질량·관절 원천 데이터)
cd ../URDF && ./run_urdf.sh                    # make_urdf.py (FreeCAD) -> teamrobot.urdf, meshes/ -> check_urdf
cd ../IsaacLab && ./run_isaac.sh convert       # URDF -> USD (Isaac Sim 6.1)
```

- 모델이나 `robot_params.json` 을 바꾸면 해당 단계부터 다시 실행합니다.
- URDF 를 손으로 고치면 다음 생성 때 덮어써집니다. 값은 `robot_params.json`, 구조는 `make_urdf.py` 에서 바꿉니다.

## 2. 좌표와 관절

- **좌표**: ROS 관례 (x 앞, y 왼쪽, z 위), m·kg·rad.
  - 차체 모델 (mm, +X 오른쪽, +Y 앞) 에서 x = Y, y = −X, z = Z.
  - `base_link` 원점 = 하판 윗면 중심. `base_footprint` = 그 아래 지면 (바퀴 Ø66 기준).
- 모든 링크 좌표축은 홈 자세에서 `base_link` 와 나란합니다 (관절 rpy = 0).
- **홈 자세 = 팔·롤 관절 0** = RM-X52 STEP 자세 (위팔 수직, 아래팔 수평 앞). 손가락 0 은 반쯤 열림 (ROBOTIS 규약).
- **팔은 ROBOTIS OpenMANIPULATOR-X 공식 URDF 를 따름**: 링크·관절 이름, 관절 간격, 축, 한계.
  - 출처: [사양 페이지](https://docs.robotis.com/docs/systems/openmanipulator_x/specification#visualizing-the-openmanipulator-x-urdf-structure), `ROBOTIS-GIT/open_manipulator` main (ee9a720) `open_manipulator_x_arm.urdf.xacro`
  - 다른 점: joint4 와 집게 사이에 손목 롤 (`wrist_roll_joint`, `gripper_link`) 을 끼워서, 집게 쪽 (손가락, `end_effector_link`) 이 41 mm 앞에 있음.
  - 관절 간격 (joint1→2 0.0595, 2→3 (0.024, 0.128), 3→4 0.124) 은 RM-X52 STEP 측정값과 차이 0 입니다.

| 관절 | 종류 | 부모 → 자식 | 축 | 범위 | 모터 |
|---|---|---|---|---|---|
| `wheel_{fl,ml,rl,fr,mr,rr}_joint` | 무한 회전 | base_link → wheel_* | +y (6개 모두) | - | XM430-W210-T 3.0 N·m, 8.06 rad/s |
| `link1_joint` | 고정 | base_link → link1 (팔 맨 아래 서보) | - | - | |
| `joint1` | 회전 | link1 → link2 | +z (왼쪽 회전 +) | **±137°** (ROBOTIS ±π, 차체 뒤 프로파일 때문에 줄임) | XM430-W350-T 4.1 N·m, 4.8 rad/s |
| `joint2` | 회전 | link2 → link3 | +y (앞으로 숙임 +) | −1.5 ~ 1.5 (ROBOTIS) | 〃 |
| `joint3` | 회전 | link3 → link4 | +y | −1.5 ~ 1.4 (ROBOTIS) | 〃 |
| `joint4` | 회전 | link4 → link5 | +y | −1.7 ~ 1.97 (ROBOTIS) | 〃 |
| `wrist_roll_joint` | 회전 | link5 → gripper_link | +x (집게 축) | ±180° (케이블 꼬임) | 〃 (추가 롤 모터) |
| `gripper_left_joint` / `gripper_right_joint` | 직선 | gripper_link → gripper_left/right_link | +y / −y (벌어짐 +) | −0.011 ~ 0.02 m (ROBOTIS) | 집게 서보 (랙·피니언) |

- **바퀴**: 6개 축을 모두 +y 로 두어 **양수 = 앞으로**. 실물은 오른쪽 모터 축이 반대 방향이라, 오른쪽 3개를 방향 반전 (DYNAMIXEL Drive Mode) 하거나 명령 부호를 바꿔야 합니다.
- **손가락**: −0.011 이 닫힘 (패드 간격 약 20 mm = STEP 자세), 0.02 면 약 82 mm (사양 최대 75 mm 는 약 0.017).
  - ROBOTIS 는 오른쪽 손가락을 mimic 으로 묶지만, Isaac Sim 6 의 URDF 가져오기는 mimic 을 Newton 스키마로만 쓰고 PhysX 에는 쓰지 않습니다.
  - 그래서 두 관절을 따로 두었습니다. 같은 명령을 주세요.
- **고정 링크**:
  - `end_effector_link`: ROBOTIS 위치 + 41 mm. 실제 패드 가운데와 0.3 mm 차이.
  - `imu_link`, `imu_top_link`: 아래·위 OpenCR 의 IMU 칩.
  - `gripper_camera_link`: UC-684, 광축이 집게 축보다 15° 아래.
  - `d435_front_link`, `d435_rear_link`: 깊이 원점 (왼쪽 IR, 앞 유리 뒤 4.3), 팀원 브래킷이라 **광축이 수평 아래 35°** (pitch 0.611). 위치는 Intel `realsense2_description` 치수 기준.
  - `lds03_front_link`, `lds03_rear_link`: LDS-03 스캔 중심 (base_link 위 48.5 mm = 지면 위 105 mm), **뒤집어 달아서 z 가 아래** (roll π). x = 장치 0° (커넥터 반대쪽으로 가정, 실물로 확인). 앞은 x 가 앞, 뒤는 x 가 뒤.
  - `tfmini_link`.
  - `*_link` 는 x = 광축, 카메라는 `*_optical_frame` (z = 광축, ROS 카메라 관례) 도 있음. 라이다는 광학 좌표 없음.
- **IMU**: OpenCR 공식 하드웨어 자료 (`ROBOTIS-GIT/OpenCR-Hardware`) 에서 칩 위치를 찾았습니다.
  - 근거: 부품 배치표 `CAD/OpenCR_REVH_XY.xls` 와 BOM.
  - 칩: U9 MPU-9250 (2020 년부터 같은 자리 ICM-20648), QFN 3 x 3.
  - 위치: 보드 부품면 (52.5, 37.5) mm = **보드 정중앙**, 칩 높이 가운데.
  - `imu_link` 는 아래 OpenCR (부품면이 아래), `imu_top_link` 는 위 OpenCR. 축은 보드 축 (x = micro USB 쪽 짧은 변, y = DYNAMIXEL 포트 반대쪽, z = 부품면).
  - OpenCR 펌웨어가 내는 축과 같은지는 로봇을 기울여 확인해야 합니다.

## 3. 질량·관성

| 묶음 | 값 | 출처 |
|---|---|---|
| PLA 출력물 15개 (LDS-03 브래킷 전) | **합계 1800 g** | 사용자 값을 판별 Bambu Studio 슬라이스 무게 비율로 나눔 (예: 윗판 뒤 726 g, 하판 뒤 261 g, 벽 169 g씩). 이전 모델 추정 (외벽 1.2 + 채움 25 %) 1434 g |
| RM-X52 | **합계 711.37 g** | ROBOTIS 사양 페이지 관성 표 (Joint 1~4) 와 합계 |
| 바퀴 | 37 g씩 | 사용자 36 g + 나사. 관성은 STL 메쉬 적분 |
| 나머지 구매품 | | 공식·사용자 질량 (XM430 82 g, Jetson 176 g, 배터리 106 g, D435 72 g (사용자), LDS-03 42 g, …) |
| 사용자 합계 뒤 출력물 | | LDS-03 브래킷 2: 슬라이스 무게 그대로 (52.3 / 54.3 g, `pla_total_g.added_after`). RealSense 브래킷 37.9 g (팀원 3MF 슬라이스) |
| 사용자 값 | | 집게 카메라 10 g ("10 g 도 안 나올 것"). 배선은 배제 (0) |

RM-X52 링크별 배분:

| URDF 링크 | 질량 | 출처 |
|---|---|---|
| link1 (맨 아래 서보, 차체 고정) | 94.0 g | 합계 711.37 − 표 Joint1~4. 무게중심·관성 모양은 xacro link1 |
| link2 | 104.8 g | 표 Joint 1 (무게중심 47.4 mm 위, CAD 46.8) |
| link3 | 142.3 g | 표 Joint 2 (CAD 무게중심과 1 mm 이내) |
| link4 | 134.7 g | 표 Joint 3 (CAD 무게중심과 1 mm 이내) |
| link5 + gripper_link 의 집게 부분 + 손가락 | 235.5 g | 표 Joint 4 를 CAD 부피 분포로 나눔. 손가락은 50.4 g 씩 |
| gripper_link 에 더한 것 | | 손목 롤 모터 82 g, RW-01, 집게 카메라·브래킷, 나사 (CAD·값 파일) |

- 표의 좌표계 C1~C4 는 xacro 의 무게중심·관성과 맞춰 URDF 축으로 바꿨습니다 (`make_urdf.py` 의 `C_ROT`, `C1_Z`).
  - 표 Joint 4 의 무게중심 (joint4 앞 60.5 mm) 과 CAD 분포 (67.1 mm) 는 6.6 mm 차이가 납니다.
- 관성: 부품마다 bbox 상자 (균일 밀도) 로 보고 링크 무게중심으로 옮겨 더함. link2~4 는 표의 관성, 바퀴는 메쉬 적분.
- 전체 (홈 자세): 무게중심 base_link 기준 (11.9, 0.1, 117.1) mm, 지면 위 173.4 mm. 정적 전복각 앞 26.9° / 뒤 32.8° / 옆 38.3°. (이전 4.739 kg 에서 LDS-03 84 g + 브래킷 107 g + RealSense 브래킷 38 g 이 더해지고, 가정 브래킷 50 g·집게 카메라 15 g·D435 6 g 이 빠짐)

## 4. 형상

- **충돌: 상자·원통만** (PhysX 에서 빠르고 안정).
  - 차체: 몸통 1 (LDS-03 2대는 이 안), 모터 6 (혼 면까지), OpenCR·TFmini·라이다 브래킷, 프로파일 3, D435 2, RealSense 브래킷, LDS-03 브래킷 2, 팔 홀더.
  - 퍽 컵 12개: 바닥 + 벽 4. 안쪽 35 mm 사각 (실제는 위 38 → 바닥 32 로 좁아짐) + 뒤 줄 받침.
  - 팔·집게: 부품마다 상자 (속이 빈 부품은 잘라서 여러 상자). 손가락은 두 축으로 잘라 L 자 모양을 따름.
  - 바퀴: Ø66 x 18.2 원통 (트레드 없음).
- **겉모양: 부품 색별 STL** (`meshes/visual/`, 링크 좌표, m).
  - 바퀴·OpenCR 는 사용자 STL 메쉬.
  - 저사양 GPU 를 위해 삼각형 수를 줄임 (차체 15만, 팔 링크 2.5만, 바퀴 8천, 손가락 6천 이하).
- 메쉬 경로는 URDF 파일 기준 상대 경로 (`meshes/visual/...`). ROS 2 에서 `package://` 가 필요하면 패키지로 감싸고 경로를 바꾸세요.

## 5. 실측해서 넣을 값 (`robot_params.json`)

`value` 와 `status` 를 고친 뒤 `./run_urdf.sh` → `../IsaacLab/run_isaac.sh convert`.

| 항목 | 지금 값 | 재는 방법 |
|---|---|---|
| `floor.static_friction / dynamic_friction` | 1.0 / 1.0 (미측정) | 잴 방법이 없어 **값을 바꿔 가며 시험** (사용자): `../IsaacLab/run_isaac.sh mu 0.4 0.6 0.8 1.0 1.2` → `mu_summary.md` 의 회전 각도·바퀴 토크를 실물 (같은 명령, Present Current) 과 비교 |
| `mass.gripper_camera_g` | 10 (사용자) | 저울로 재면 고침 |
| `mass.cables_g` (+ `pos_mm`) | 0 (사용자: 배제) | 배선·전원선·커넥터를 모아서 저울, 대략 위치 |
| `actuators.arm_*` | 강성 19 / 감쇠 0.85 (**DYNAMIXEL 기본 게인 환산**, 사용자: 기본값) | Position P 800 → 4074 PWM/rad, PWM 885 = 4.1 N·m → 19 N·m/rad, 감쇠 = 역기전력 4.1/4.82. 위치 I 가 0 이라 실물도 중력만큼 처짐 (joint2 약 0.06 rad) |
| `actuators.wheel_damping` | 0.48 (**기본 게인 환산**) | Velocity P 100 → 0.11 + 역기전력 0.37 N·m·s/rad. 실물의 Velocity I 는 시뮬 구동기에 없음 |
| `actuators.*_armature` | 바퀴 0.005, 팔 0.01 (추정) | 감속기 반사 관성. 실물 응답을 맞출 때 같이 조정 |
| `measure_later.*` | | 관절 0점·방향 (DYNAMIXEL Wizard), 집게 명령 ↔ 손가락 간격, 집게 카메라 보정, IMU 축, **LDS-03 0° 방향·스캔 높이** |

## 6. 파일

| 파일 | 내용 |
|---|---|
| `make_urdf.py` | FreeCAD 1.1.4 스크립트: 원천 데이터 + FCStd + 값 파일 -> URDF, 메쉬, 보고서 |
| `run_urdf.sh` | `make_urdf.py` (SIGKILL 137 이면 4번까지) -> `check_urdf` |
| `robot_params.json` | 실측·설정값 (5절) |
| `urdf_source.json` | `../6WD_Chassis/build_rover.py` [U] 가 씀 (부품별 링크·질량·무게중심·bbox, 관절 점, 센서) |
| `teamrobot.urdf`, `meshes/visual/` | 결과 |
| `urdf_report.json`, `make_urdf.log`, `check_urdf.log` | 링크별 질량·무게중심·관성, 전체 무게중심·전복각, IMU·센서 위치, PLA 배분, 검사 |

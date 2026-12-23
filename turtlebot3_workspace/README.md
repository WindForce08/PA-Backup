# turtlebot3_workspace

TurtleBot3 Waffle Pi 를 공식 bringup 패키지 없이 움직여 보는 실습 작업 공간이다.
ROS 2 노드, launch, 설정, OpenCR 펌웨어를 모두 직접 작성했고, 공식 패키지에서는 URDF 와 메쉬만 가져왔다.

- ROS 2 lyrical, C++ (ament_cmake)
- 로봇: TurtleBot3 Waffle Pi (Raspberry Pi 4 + OpenCR, 바퀴 모터 XL430-W250 ID 1·2)
- ROS 도메인 57 (`tools/pi.conf`)

실제로 실행할 때의 단계별 명령은 [실행_명령어.md](실행_명령어.md) 에 있다.

---

## 구성

```
PC                                   Pi                                 OpenCR
keyboard_teleop ──/cmd_vel──▶  base_driver_node ──USB 직렬 (ASCII)──▶  opencr_base
(teleop 패키지)   Wi-Fi, DDS    (bringup 패키지)  ◀── 상태 50 Hz ──────  (펌웨어)
                                 │                                      │
rviz2 ◀── /odom /imu /tf ────────┘                                      └─ 바퀴 모터 2개, IMU
          /joint_states
```

| 폴더 | 내용 |
|---|---|
| [src/bringup/](src/bringup/) | 바퀴 드라이버 노드, launch, URDF·메쉬, RViz 설정 |
| [src/teleop/](src/teleop/) | 키보드 조종 노드 |
| [firmware/opencr_base/](firmware/opencr_base/) | OpenCR Arduino 펌웨어 |
| [tools/](tools/) | Pi 찾기·올리기·실행 스크립트, PC 쪽 ROS 환경 |
| [실행_명령어.md](실행_명령어.md) | 실행 순서와 문제 해결 |

---

## 빠른 시작

### 로봇 없이 PC 에서만

```bash
cd ~/GIT/turtlebot3_workspace
source /opt/ros/lyrical/setup.bash
colcon build
source install/setup.bash
export ROS_DOMAIN_ID=57
ros2 launch bringup bringup.launch.py rviz:=true     # hardware:=fake (기본)
# 다른 터미널, 같은 환경
ros2 run teleop keyboard_teleop
```

`hardware:=fake` 는 받은 속도를 그대로 적분해 `/odom` 과 바퀴 각도를 낸다. 하드웨어 없이 TF·RViz·teleop 을 확인할 때 쓴다.

### 실제 로봇

```bash
tools/pi.sh find        # Pi 주소 찾기
tools/pi.sh sync        # src/ 를 Pi 로 복사
tools/pi.sh build       # Pi 에서 빌드
tools/pi.sh start       # Pi 의 tmux 세션 tb3_bringup 에서 hardware:=opencr lidar:=true 로 실행 (라이다 빼기: lidar:=false)
tools/pi.sh log         # 실행 로그 보기

source tools/pc_env.bash          # PC 터미널: 도메인 57, Pi 주소, DDS 설정
ros2 run teleop keyboard_teleop

tools/pi.sh stop        # 끝낼 때 (Ctrl-C → 바퀴 정지, 토크 끔)
```

---

## bringup 패키지

### launch

`bringup.launch.py` 는 `robot_state_publisher`, `base_driver_node`, 그리고 선택적으로 RViz 를 띄운다.

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `hardware` | `fake` | `fake` (PC 만) 또는 `opencr` |
| `port` | `/dev/ttyACM0` | OpenCR USB 직렬 포트 |
| `rviz` | `false` | RViz 실행 |
| `params_file` | `config/base_driver.yaml` | 드라이버 설정 파일 |
| `use_sim_time` | `false` | 시뮬레이터 `/clock` 사용 |

### base_driver_node 토픽

| 방향 | 토픽 | 형식 | 비고 |
|---|---|---|---|
| 구독 | `/cmd_vel` | `TwistStamped` | `use_stamped_cmd_vel: false` 면 `Twist` |
| 발행 | `/odom` | `Odometry` | 30 Hz, 바퀴 엔코더로 계산 |
| 발행 | `/joint_states` | `JointState` | `wheel_left_joint`, `wheel_right_joint` |
| 발행 | `/imu` | `Imu` | `hardware:=opencr` 일 때만 |
| 발행 | `/battery_state` | `BatteryState` | `hardware:=opencr` 일 때만, 1 Hz, 전압만 (나머지 NaN), 배터리 없으면 `present: false` |
| TF | `odom → base_footprint` | | `publish_tf: true` |

### 주요 설정 ([config/base_driver.yaml](src/bringup/config/base_driver.yaml))

| 항목 | 값 | 비고 |
|---|---|---|
| `wheel_radius` | 0.033 m | |
| `wheel_separation` | 0.288 m | URDF 바퀴 관절 y = ±0.144 |
| `max_linear_vel` | 0.26 m/s | |
| `max_angular_vel` | 1.82 rad/s | |
| `cmd_timeout` | 0.5 s | 이 시간 동안 `/cmd_vel` 이 없으면 정지 |
| `sound` | true | bringup 연결 때 올라가는 "삐빅", 종료 때 내려가는 음 (OpenCR 부저) |
| `left_wheel_reversed` / `right_wheel_reversed` | false / true | 2026-12-21 주행 시험으로 맞춘 값 |

전진·회전 방향이 반대로 나오면 바퀴 반전 값 두 개를 바꾸고 다시 빌드한다.

---

## teleop 패키지

`keyboard_teleop` 은 키를 누를 때마다 속도를 한 단계씩 바꾸고, 10 Hz 로 계속 보내서 드라이버의 0.5 초 정지 시간을 넘기지 않게 한다.

| 키 | 동작 |
|---|---|
| `w` / `x` | 직진 +0.01 / −0.01 m/s |
| `a` / `d` | 왼쪽 / 오른쪽 회전 0.1 rad/s 씩 |
| `s`, 스페이스 | 정지 |
| `q`, Ctrl-C | 정지 명령을 보내고 종료 |

설정은 [config/keyboard_teleop.yaml](src/teleop/config/keyboard_teleop.yaml).

---

## OpenCR 펌웨어 (opencr_base)

PC 와 USB 직렬로 한 줄짜리 ASCII 메시지를 주고받는다.

| 방향 | 메시지 | 뜻 |
|---|---|---|
| PC → OpenCR | `V <왼쪽> <오른쪽>` | 바퀴 각속도 명령 (rad/s) |
| | `T <0\|1>` | 토크 끔 / 켬 |
| | `Z` | 바퀴 위치 0 으로 |
| | `?` | 상태 요청 |
| | `K <1\|2>` | 알림음: 1 = 연결 (올라가는 "삐빅"), 2 = 종료 (내려가는 음) |
| OpenCR → PC | `S <ms> <위치 2> <속도 2> <쿼터니언 4> <자이로 3> <가속도 3>` | 상태, 50 Hz |
| | `B <전압> <none\|ok\|low\|critical>` | 배터리 (약 3초 평균), 1 Hz |
| | `I <글>` / `E <글>` | 정보 / 오류 |

- 0.5 초 동안 `V` 가 오지 않으면 바퀴를 세운다
- 모터가 안 보이면 1 초마다 다시 찾는다 (배터리를 나중에 켜도 됨)
- 켜진 뒤 약 6 초 동안 IMU 를 보정하므로 로봇을 움직이지 않는다
- 배터리 감시 (2026-12-23): 10.5 V 밑이면 `low` 로 1분마다 짧게 "삑" 한 번, 9.9 V 밑이면 `critical` 로 10초마다 "삑삑". 0.3 V 더 올라가야 풀린다. 5 V 밑(USB 전원만)은 `none` 으로 울리지 않는다. 기준값·소리는 펌웨어 앞쪽 `BATT_`·`BEEP_` 상수

컴파일·업로드는 PC 에서 한다 (Pi 에서는 업로더가 돌지 않는다). 명령은 [실행_명령어.md 9절](실행_명령어.md#9-opencr-펌웨어-올리기-pc-에서만).

필요한 것: arduino-cli, OpenCR 보드 코어 1.5.3, Dynamixel2Arduino 0.8.2.

---

## tools

| 파일 | 하는 일 |
|---|---|
| [pi.sh](tools/pi.sh) | `find` `check` `preview` `sync` `build` `start` `log` `stop` |
| [pi.conf](tools/pi.conf) | Pi 사용자·호스트 이름, Pi 작업 공간 경로, 도메인, 포트, tmux 세션 이름 |
| [pc_env.bash](tools/pc_env.bash) | PC 터미널에서 `source` 하면 도메인·Pi 주소·DDS 설정을 맞춤 |
| [fastdds_peers.xml](tools/fastdds_peers.xml) | Wi-Fi 고정 피어 연결용 Fast DDS 프로필 |

- Pi 주소는 날마다 바뀔 수 있어서 `pi.sh` 가 이름 조회 → ARP 표 → 서브넷 훑기 순으로 찾고, ssh 호스트 키로 우리 Pi 인지 확인한다. `PI_IP=<주소>` 를 앞에 붙이면 찾기를 건너뛴다
- Pi 의 `~/.bashrc` 는 다른 작업 공간을 불러오므로 Pi 쪽 명령은 모두 `bash --norc` 깨끗한 셸에서 실행한다
- `stop` 은 이 실습의 tmux 세션에 Ctrl-C 만 보낸다. Pi 에서 `tmux kill-server` 는 다른 세션까지 죽이므로 쓰지 않는다

---

## 아직 없는 것

- 카메라 드라이버 노드 (`bringup.launch.py` 의 3번 자리). 라이다는 `lidar:=true` 로 공식 `coin_d4_driver` 를 띄움 (Pi 에 `ros-lyrical-coin-d4-driver` 설치 필요)
- SLAM·내비게이션

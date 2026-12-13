# 실물 시험 A–D 명령 — 2026-12-09 오후, 우리 로봇(windforce08-rbp4), 도메인 31

터미널마다 그대로 복사해 붙인다. 근거: `src/docs/real-test-checklist-2026-12-09.md` 0–1절, `real-robot-test-guide-2026-12-08.md` 3절 A–D(f01c615), `real-robot-bringup.md` 1–2절.

- 주소: PC `10.2.150.180`(wlp128s20f3), Pi `10.2.150.204`(15:21 켜짐, 이름 windforce08-rbp4.local로도 풀림. 오전엔 .253). 바뀌면 아래 숫자만 고친다.
- **[승인]** 줄은 사용자 승인 뒤에만 친다. 순서: ① Pi 읽기 점검 → ② [승인] OpenCR 복구 → ③ [승인] Pi 판 → ④ PC 대시보드·비상 정지 준비 → ⑤ [승인] A → ⑥ B → ⑦ C → ⑧ D.
- PC에는 tmux가 없다. PC 명령은 터미널 창을 하나씩 따로 연다(Claude가 대신 띄울 때는 `$S1/run.sh <이름> <명령>`, 끄기 `$S1/stop.sh <이름>` = Ctrl+C).
- **Pi bringup은 tmux 안에서 Ctrl+C로만 끈다.** kill·SIGTERM은 팔 토크가 남는다. Pi OS 종료는 사람이 직접 한다.

## ① Pi 읽기 점검 (PC, 승인 필요 없음, Pi에 쓰지 않음)

```bash
bash ~/GIT/LogiCat/real_2026-12-09/s1/pi_read.sh
```
- 통과: 접속됨, 시계 차이 `통과(0.1 s 안)`, `/dev/ttyACM0`을 연 프로세스 `없음`, tmux 세션 없음(또는 bringup 없음), ROS 프로세스 없음.
- 주소가 바뀌었으면 `PI_IP=<주소> bash …/pi_read.sh`.

## ② [승인] OpenCR 펌웨어 복구 (Pi, 가이드 1.2절) — 승인 전에는 치지 않는다

```bash
ssh windforce08@windforce08-rbp4.local      # 이름이 안 되면 windforce08@10.2.150.204
cd ~/opencr_firmwares/opencr_update && ./update.sh /dev/ttyACM0 turtlebot3_manipulation.opencr
```
- ①에서 `/dev/ttyACM0`을 쓰는 것이 없을 때만 한다. 결과 확인은 A의 bringup 로그(`OpenCR Model Number 20480`).

## ③ [승인] Pi 판 (가이드 1.1절: 가 07e77e4 그대로 / 나 real_estop.sh만 / 다 04dc034로 맞춤)

- 가·나·다 모두 아래 A·C 명령이 그대로 된다(두 판 다 `robot`·`camera` 인자와 `auto_slam.launch.py`가 있음, 15:10 확인).

## ④ PC 터미널 미리 띄우기 (승인 필요 없음)

모든 PC 터미널 첫 줄(도메인 31, Pi 정적 피어, `fastdds_peers.xml`, 공유 install):
```bash
source ~/GIT/LogiCat/real_2026-12-09/s1/env.bash      # Pi 주소가 바뀌면: PI_IP=<주소> source …/env.bash
```

**PC-1 대시보드**
```bash
source ~/GIT/LogiCat/real_2026-12-09/s1/env.bash
python3 src/tools/dev/mission_dashboard.py --expect-domain 31
```
→ 브라우저 http://127.0.0.1:8765/ . 기록은 `~/GIT/LogiCat/mission_events_*.jsonl`.

**PC-2 비상 정지 (쳐 두고 Enter만 남긴다)**
```bash
bash ~/GIT/LogiCat/real_2026-12-09/s1/estop.sh
```
- 구독자를 1 s 기다렸다 보내고, 못 찾으면 그래도 10번 보낸다. 직접 치려면 env.bash 뒤 `ros2 topic pub --once /estop std_msgs/msg/Empty`(구독자를 못 찾으면 안 갈 수 있음).
- 풀기: `ros2 service call /hw/reset std_srvs/srv/Trigger`. Pi 예비 정지: `bash ~/LogiCat/src/tools/dev/real_estop.sh`(가 판은 navigate_to_pose만 취소).

## ⑤ [승인] A. Pi bringup `robot:=team` (Pi, 새 tmux 세션 `bringup`)

```bash
tmux new-session -d -s bringup bash -c "source /opt/ros/lyrical/setup.bash && source ~/LogiCat/install/setup.bash && \
  export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=10.2.150.180 && \
  ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware robot:=team camera:=true \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0 2>&1 | tee -ia ~/bringup_\$(date +%Y%m%d).log; exec bash"
```
- 기존 셸에서 바로 `ros2 launch` 하지 않는다(.bashrc가 waffle_mpx 작업 공간을 먼저 잡음). 위처럼 새 tmux 세션 `bash -c`로.
- 팔이 옆으로 크게 돌기 시작하면(관절1 약 86°) 팔을 받친 채 `tmux attach -t bringup` → Ctrl+C.

확인 (Pi):
```bash
grep -a -E "Model Number|Connected|Not connected|wheels_reversed|goal current|ERROR" ~/bringup_$(date +%Y%m%d).log | tail -20
```
- 통과: `OpenCR Model Number 20480`, `Connected manipulator`, `Connected wheels`. `wheels_reversed: negating …` WARN은 정상. `Not connected`면 OpenCR이 아직 usb_to_dxl(②).
- 다 판이면 `Set gripper goal current: 80 raw (0.215 A)`, `Failed to write gripper goal current` 없음.

확인 (PC, env.bash 뒤):
```bash
ros2 control list_controllers                     # 6개 active
ros2 topic list | grep -E "^/(scan|odom|joint_states|camera/color/image_raw/compressed)$"
ros2 topic echo --once /joint_states --field position   # ≈ [0, -0.446, -1.072, 1.985] (+ 그리퍼)
```

## ⑥ B. PC Cartographer (승인 필요 없음, 움직임 없음)

**PC-3**
```bash
source ~/GIT/LogiCat/real_2026-12-09/s1/env.bash
ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py start_rviz:=false
```
- 이때 지도 원점이 정해진다. **시험이 끝날 때까지 다시 켜지 않는다**(다시 켜야 하면 로봇을 테이프 자리로 되돌린 뒤).
- 지도 확인(그림 파일): `python3 ~/GIT/LogiCat/real_2026-12-09/s1/map_png.py`(env.bash 뒤) 또는 RViz를 따로.

## ⑦ C. Pi Nav2 (Pi, 새 tmux 세션 `nav2`, 띄우기만)

```bash
tmux new-session -d -s nav2 bash -c "source /opt/ros/lyrical/setup.bash && source ~/LogiCat/install/setup.bash && \
  export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=10.2.150.180 && \
  ros2 launch turtlebot3_manipulation_bringup auto_slam.launch.py start_cartographer:=false start_nav2:=true \
  start_explore:=false max_speed:=0.08 max_turn:=0.4 reverse:=false backup:=false 2>&1 | tee -ia ~/nav2_\$(date +%Y%m%d).log; exec bash"
```
확인 (Pi): `grep -a "Managed nodes are active" ~/nav2_$(date +%Y%m%d).log` — 20–45 s 안.
끄기: `tmux attach -t nav2` → Ctrl+C.

## ⑧ D. H1–H7 하드웨어 감시 `hardware_only:=true` (PC, 승인 필요 없음, 움직임 없음)

**PC-4**
```bash
source ~/GIT/LogiCat/real_2026-12-09/s1/env.bash
ros2 launch logicat_mission real.launch.py hardware_only:=true
```
**PC-5**
```bash
source ~/GIT/LogiCat/real_2026-12-09/s1/env.bash
ros2 topic echo /hw/state
```
- 통과: H01–H06 모두 정상(모터 응답, 과부하·과열, 카메라 프레임, 배터리, `/scan`·`/odom`·`/joint_states`·컨트롤러, `map → odom`, 시각 차). 대시보드 "로봇 왕복 ms" 50 ms 미만. "준비 안 됨" 항목이 남으면 그것이 무엇인지 적는다.
- 끝나면 **PC-4에서 Ctrl+C**(H단계에서 미션을 따로 띄움).

## 끄는 순서 (체크리스트 3절)

PC 미션·단독 노드 Ctrl+C → 대시보드 Ctrl+C → Pi `tmux attach -t nav2` Ctrl+C → **팔 받치고** `tmux attach -t bringup` Ctrl+C → PC Cartographer Ctrl+C → Pi OS 종료는 사람.

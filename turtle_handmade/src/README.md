# turtle_handmade/src

| 패키지 | 하는 일 |
|---|---|
| `handmade_gazebo` | TurtleBot3 **Waffle Pi** 를 gz sim 의 **turtlebot3_world** 에 띄우고 ROS 2 토픽으로 연결 |
| `handmade_slam` | slam_toolbox 로 `/scan` → `/map`, RViz, 지도 저장 |

`handmade_gazebo` 의 `models/`, `urdf/`, `worlds/`, `config/turtlebot3_waffle_pi_bridge.yaml` 은
ROBOTIS `turtlebot3_simulations` 2.3.7 (Apache-2.0, `LICENSE.turtlebot3`) 에서 가져왔다.
`turtlebot3_gazebo` 패키지나 `TURTLEBOT3_MODEL` 환경 변수 없이 혼자 돈다.

원본에서 바꾼 것

| 파일 | 바꾼 것 | 이유 |
|---|---|---|
| `urdf/turtlebot3_waffle_pi.urdf` | 메쉬 경로 `package://turtlebot3_gazebo` → `package://handmade_gazebo` | 이 패키지 안의 메쉬를 쓰도록 |
| `models/turtlebot3_waffle_pi/model.sdf` | `gz_frame_id` → `frame_id` | Gazebo 10 에서 `gz_frame_id` 는 폐기 예정 |
| 〃 | IMU 에 `<frame_id>imu_link</frame_id>` 추가 | 없으면 `/imu` frame 이 `waffle_pi/imu_link/tb3_imu` 로 나와 TF 와 안 맞음 |
| `worlds/turtlebot3_world.world` | Fuel(인터넷) 바닥·조명 → 직접 정의 | 오프라인에서도 돌도록 |
| `models/turtlebot3_common/meshes/` | Waffle Pi 가 쓰는 4개만 (본체·LDS·바퀴 2) | 원본 40 MB → 10 MB |

## 빌드

```bash
cd ~/GIT/turtle_handmade
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 실행

```bash
# 터미널 1 : Gazebo + SLAM + RViz 한 번에
ros2 launch handmade_slam sim_slam.launch.py

# 터미널 2 : 키보드 조종 (w/x 앞뒤, a/d 회전, s 정지, q 끝)
ros2 run handmade_gazebo teleop_key.py

# 다 돌았으면 지도 저장 → maps/tb3_world.pgm, maps/tb3_world.yaml
ros2 run handmade_slam save_map.sh src/handmade_slam/maps/tb3_world
```

따로 띄울 때:

```bash
ros2 launch handmade_gazebo sim.launch.py            # 시뮬레이터만 (gui:=false 면 창 없이)
ros2 launch handmade_slam slam.launch.py             # SLAM + RViz 만 (실물이면 use_sim_time:=false)
```

시작 위치는 공식과 같은 `x_pose:=-2.0 y_pose:=-0.5` 가 기본.

## 데이터 흐름

```text
gz sim (models/turtlebot3_waffle_pi/model.sdf)
   DiffDrive ── odom, /tf ──────────┐
   LDS (gpu_lidar) ── scan ─────────┤
   IMU ── imu ──────────────────────┤  parameter_bridge (config/turtlebot3_waffle_pi_bridge.yaml)
   JointStatePublisher ─────────────┤        │
   camera ── camera/camera_info ────┘        ▼
                              /odom /tf /scan /imu /joint_states /clock /camera/camera_info
   camera ── camera/image_raw ── image_bridge ──▶ /camera/image_raw
/cmd_vel (TwistStamped) ── bridge ──▶ DiffDrive

robot_state_publisher : urdf/turtlebot3_waffle_pi.urdf + /joint_states → /tf (바퀴), /tf_static
slam_toolbox          : /scan + odom→base_footprint → /map, map→odom
```

## 고칠 곳

- 방 : `handmade_gazebo/worlds/` 에 월드 추가 후 `world:=파일이름`
- 토픽 연결 : `handmade_gazebo/config/turtlebot3_waffle_pi_bridge.yaml`
- SLAM 값 : `handmade_slam/config/slam_toolbox.yaml` (원본에서 바꾼 줄에 `# ←` 표시, LiDAR 거리는 LDS 0.12–3.5 m)

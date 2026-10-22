"""TeamRobot 주행 과제 (Direct RL): 무작위 목표점까지 6륜 스키드 조향으로 가기.

행동 2개 = 왼쪽·오른쪽 바퀴 속도 [-1, 1] x 최대 속도. 팔·집게는 홈 자세 위치 명령으로 고정.
관측 11개 = 몸체 속도 (x, y), 요 각속도, 중력 방향 (3), 몸체 좌표 목표 (x, y), 목표 거리, 이전 행동 (2).
학습 파이프라인 확인용 예제 과제이며, 퍽 집기·컵 넣기 같은 실제 과제는 이 구조를 바탕으로 따로 만든다.
"""

from __future__ import annotations

from isaaclab_physx.physics import PhysxCfg

from isaaclab.assets import ArticulationCfg
from isaaclab.envs import DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils import configclass

from .robot_cfg import FLOOR_MATERIAL, TEAMROBOT_CFG


@configclass
class TeamRobotDriveEnvCfg(DirectRLEnvCfg):
    # env (제어 30 Hz = 물리 120 Hz / 4)
    decimation = 4
    episode_length_s = 12.0
    action_space = 2
    observation_space = 11
    state_space = 0

    # simulation (PhysX GPU, 저사양 기본값)
    sim: SimulationCfg = SimulationCfg(dt=1 / 120, render_interval=decimation, physics=PhysxCfg(), physics_material=FLOOR_MATERIAL)

    # robot
    robot_cfg: ArticulationCfg = TEAMROBOT_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

    # scene (8 GB GPU: 64 환경부터 시작해 메모리를 보며 늘림)
    scene: InteractiveSceneCfg = InteractiveSceneCfg(
        num_envs=64, env_spacing=6.0, replicate_physics=True, clone_in_fabric=True
    )

    # task
    goal_distance_range = (1.0, 2.5)  # [m]
    goal_radius = 0.15  # [m]
    start_yaw_range = (-3.14159, 3.14159)  # [rad]
    tilt_limit = 0.6  # 중력 방향 z 성분이 -tilt_limit 보다 크면 (약 53° 이상 기울면) 넘어짐으로 종료

    # reward scales
    rew_progress = 20.0
    rew_reached = 10.0
    rew_action_rate = -0.05
    rew_time = -0.02
    rew_tipped = -10.0

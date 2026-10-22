"""TeamRobot 6WD 로버 + RM-X52 (손목 롤) Isaac Lab 3.0 관절체 설정.

USD 는 ``convert_urdf.py`` 가 ``../URDF/teamrobot.urdf`` 에서 만든다 (``usd/teamrobot/teamrobot.usda``).
관절 이름·한계·질량은 URDF 를 따른다 (팔은 ROBOTIS OpenMANIPULATOR-X 이름: joint1~4, gripper_left/right_joint + wrist_roll_joint).
구동기 게인과 바닥 마찰은 ``../URDF/robot_params.json`` 에서 읽는다 (실측하면 그 파일만 고침).

모터 (ROBOTIS e-Manual, 12 V):
  바퀴 XM430-W210-T 정지 토크 3.0 [N·m], 무부하 77 rpm = 8.06 [rad/s]
  팔·손목 롤·집게 XM430-W350-T 정지 토크 4.1 [N·m], 무부하 46 rpm = 4.82 [rad/s]
바퀴 관절 축은 6개 모두 +y (왼쪽) 이라 양수 = 앞으로 굴러감. 실물 오른쪽 모터는 축이 반대라 방향 반전 (Drive Mode) 필요.
감속기 반사 관성 (armature) 을 꼭 넣을 것: 바퀴 자체 관성 (2.5e-5 kg·m²) 만으로는 접촉 마찰에 바퀴 속도가 튀어 제자리 회전이 안 됨.
"""

from __future__ import annotations

import json
import os

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.sim.spawners.materials import RigidBodyMaterialBaseCfg

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
USD_PATH = os.path.join(ROOT, "usd", "teamrobot", "teamrobot.usda")
URDF_REPORT = os.path.join(ROOT, "..", "URDF", "urdf_report.json")
ROBOT_PARAMS = os.path.join(ROOT, "..", "URDF", "robot_params.json")

WHEEL_JOINTS_LEFT = ["wheel_fl_joint", "wheel_ml_joint", "wheel_rl_joint"]
WHEEL_JOINTS_RIGHT = ["wheel_fr_joint", "wheel_mr_joint", "wheel_rr_joint"]
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "wrist_roll_joint"]
FINGER_JOINTS = ["gripper_left_joint", "gripper_right_joint"]
GRIPPER_CLOSED, GRIPPER_OPEN = -0.011, 0.02  # [m] ROBOTIS 손가락 관절 범위 (-0.011 = 패드 간격 약 20 mm)

WHEEL_RADIUS = 0.033  # [m] 사용자 STL 바퀴 Ø66
WHEEL_SPEED_MAX = 77 * 2 * 3.141592653589793 / 60  # [rad/s]


def _params() -> dict:
    """``robot_params.json`` 의 값만 꺼냄 ({묶음: {이름: 값}})."""
    with open(ROBOT_PARAMS, encoding="utf-8") as f:
        raw = json.load(f)
    return {g: {k: v["value"] for k, v in d.items() if isinstance(v, dict) and "value" in v} for g, d in raw.items() if not g.startswith("_")}


PARAMS = _params()
FLOOR_MATERIAL = RigidBodyMaterialBaseCfg(
    static_friction=PARAMS["floor"]["static_friction"], dynamic_friction=PARAMS["floor"]["dynamic_friction"]
)
"""바닥·로봇 기본 재질 (둘 다 같은 값이라 접촉 마찰 = 이 값). ``SimulationCfg.physics_material`` 과 바닥에 함께 넣음."""


def _base_height() -> float:
    """base_link 원점 (하판 윗면 중심) 의 지면 위 높이 [m]. URDF 보고서가 없으면 차체 모델 값."""
    try:
        with open(URDF_REPORT, encoding="utf-8") as f:
            return -float(json.load(f)["ground_z_base"])
    except (OSError, KeyError, ValueError):
        return 0.05625


TEAMROBOT_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=USD_PATH,
        activate_contact_sensors=False,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=8,
            solver_velocity_iteration_count=1,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, _base_height() + 0.003),
        joint_pos={".*": 0.0},
        joint_vel={".*": 0.0},
    ),
    actuators={
        # 바퀴: 속도 제어 (강성 0, 감쇠 = 속도 오차당 토크)
        "wheels": ImplicitActuatorCfg(
            joint_names_expr=["wheel_.*_joint"],
            joint_effort_limit=3.0,
            joint_velocity_limit=WHEEL_SPEED_MAX,
            stiffness=0.0,
            damping=PARAMS["actuators"]["wheel_damping"],
            armature=PARAMS["actuators"]["wheel_armature"],
        ),
        # 팔 4관절 + 손목 롤: 위치 제어 (속도 한계 4.8 rad/s = ROBOTIS URDF)
        "arm": ImplicitActuatorCfg(
            joint_names_expr=["joint[1-4]", "wrist_roll_joint"],
            joint_effort_limit=4.1,
            joint_velocity_limit=4.8,
            stiffness=PARAMS["actuators"]["arm_stiffness"],
            damping=PARAMS["actuators"]["arm_damping"],
            armature=PARAMS["actuators"]["arm_armature"],
        ),
        # 집게 손가락 2개 (각각 직선 관절, mimic 없음 - 같은 명령을 줄 것)
        "fingers": ImplicitActuatorCfg(
            joint_names_expr=["gripper_.*_joint"],
            joint_effort_limit=20.0,
            joint_velocity_limit=0.05,
            stiffness=PARAMS["actuators"]["gripper_stiffness"],
            damping=PARAMS["actuators"]["gripper_damping"],
        ),
    },
)
"""TeamRobot 6WD + RM-X52 관절체 설정 (홈 자세 = 모든 관절 0)."""

"""TeamRobot URDF -> USD (Isaac Sim 6.1 URDF 가져오기 3.0, Isaac Lab UrdfConverter). 창 없이 실행.

    ~/pa-course/IsaacLab-6.1/.venv/bin/python convert_urdf.py
    -> usd/teamrobot/teamrobot.usda (+ payloads/)

차체는 고정하지 않음 (이동 로봇). 고정 관절 (센서 기준 좌표 등) 은 부모 링크에 합침. 자기 충돌은 끔.
충돌 형상은 URDF 의 상자·원통 그대로 (메쉬 충돌 없음).
"""

import argparse
import os

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="TeamRobot URDF -> USD")
parser.add_argument("--urdf", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "URDF", "teamrobot.urdf"))
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
args_cli.headless = True
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    # 가져오기 3.0 은 출력 폴더가 있으면 <이름>_1 로 새로 만들므로, 이전 USD 를 지우고 같은 경로에 만든다
    import glob
    import shutil

    for d in glob.glob(os.path.join(HERE, "usd", "teamrobot*")):
        shutil.rmtree(d)
    from teamrobot_isaac.robot_cfg import PARAMS

    A = PARAMS["actuators"]
    drive = UrdfConverterCfg.JointDriveCfg(
        drive_type="force",
        target_type={"wheel_.*_joint": "velocity", "joint[1-4]": "position", "wrist_roll_joint": "position",
                     "gripper_.*_joint": "position"},
        gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(
            stiffness={"wheel_.*_joint": A["wheel_damping"], "joint[1-4]": A["arm_stiffness"], "wrist_roll_joint": A["arm_stiffness"],
                       "gripper_.*_joint": A["gripper_stiffness"]},
            damping={"wheel_.*_joint": 0.0, "joint[1-4]": A["arm_damping"], "wrist_roll_joint": A["arm_damping"],
                     "gripper_.*_joint": A["gripper_damping"]},
        ),
    )
    cfg = UrdfConverterCfg(
        asset_path=os.path.realpath(args_cli.urdf),
        usd_dir=os.path.join(HERE, "usd"),
        fix_base=False,
        merge_fixed_joints=True,
        self_collision=False,
        collision_from_visuals=False,
        robot_type="Mobile Manipulators",
        force_usd_conversion=True,
        joint_drive=drive,
    )
    conv = UrdfConverter(cfg)
    print(f"[TeamRobot] USD: {conv.usd_path}")
    with open(os.path.join(HERE, "convert_urdf.log"), "w", encoding="utf-8") as f:
        f.write(f"URDF {cfg.asset_path}\nUSD {conv.usd_path}\n완료\n")


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()

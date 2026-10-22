"""TeamRobot USD 물리 확인 (Isaac Sim 6.1 / Isaac Lab 3.0, 창 없이, 로봇 1대).

    ~/pa-course/IsaacLab-6.1/.venv/bin/python sim_check.py [--image]

순서: 2 s 가만히 (6바퀴 접지, 차체 높이·기울기, 팔 처짐) -> 3 s 직진 (바퀴 5 rad/s) -> 3 s 제자리 회전 (좌 -4 / 우 +4 rad/s)
-> 2 s 팔·손목·집게 목표 위치. 결과 sim_check.json, sim_check.log (+ --image 면 img/sim_*.png, 카메라 렌더링이라 VRAM 더 씀).
"""

import argparse
import json
import math
import os

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="TeamRobot 물리 확인")
parser.add_argument("--image", action="store_true", help="카메라 1대로 장면 그림 저장 (렌더링 켬)")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
args_cli.headless = True
if args_cli.image:
    args_cli.enable_cameras = True
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import Articulation  # noqa: E402
from isaaclab_physx.physics import PhysxCfg  # noqa: E402

from teamrobot_isaac.robot_cfg import (  # noqa: E402
    ARM_JOINTS, FINGER_JOINTS, FLOOR_MATERIAL, GRIPPER_CLOSED, TEAMROBOT_CFG, WHEEL_JOINTS_LEFT, WHEEL_JOINTS_RIGHT, WHEEL_RADIUS,
    _base_height,
)

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = open(os.path.join(HERE, "sim_check.log"), "w", encoding="utf-8")


def L(*a):
    s = " ".join(str(x) for x in a)
    print("[TeamRobot]", s)
    LOG.write(s + "\n")
    LOG.flush()


def main():
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=1 / 120, device=args_cli.device, physics=PhysxCfg(),
                                                              physics_material=FLOOR_MATERIAL))
    gcfg = sim_utils.GroundPlaneCfg(physics_material=FLOOR_MATERIAL)
    gcfg.func("/World/ground", gcfg)
    lcfg = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.85, 0.85, 0.85))
    lcfg.func("/World/Light", lcfg)
    robot = Articulation(TEAMROBOT_CFG.replace(prim_path="/World/Robot"))
    cam = None
    if args_cli.image:
        from isaaclab.sensors.camera import Camera, CameraCfg

        cam = Camera(CameraCfg(prim_path="/World/ViewCam", update_period=0, height=480, width=640, data_types=["rgb"],
                               spawn=sim_utils.PinholeCameraCfg(focal_length=18.0, clipping_range=(0.05, 50.0))))
    sim.reset()
    dt = sim.get_physics_dt()
    L(f"바닥·로봇 마찰 (robot_params.json): 정지 {FLOOR_MATERIAL.static_friction}, 미끄럼 {FLOOR_MATERIAL.dynamic_friction}")
    L(f"관절 {robot.num_joints}: {robot.joint_names}")
    L(f"링크 {robot.num_bodies}: {robot.body_names}")
    try:
        masses = robot.data.body_mass.torch
        L(f"링크 질량 합 {float(masses[0].sum()):.3f} kg")
    except Exception as e:  # noqa: BLE001
        L(f"링크 질량 읽기 생략 ({e})")
    left, _ = robot.find_joints(WHEEL_JOINTS_LEFT, preserve_order=True)
    right, _ = robot.find_joints(WHEEL_JOINTS_RIGHT, preserve_order=True)
    hold, _ = robot.find_joints(ARM_JOINTS + FINGER_JOINTS, preserve_order=True)
    arm, _ = robot.find_joints(ARM_JOINTS, preserve_order=True)
    fing, _ = robot.find_joints(FINGER_JOINTS, preserve_order=True)
    wheels = list(left) + list(right)
    cmd = robot.actuators.target_command
    res = {}

    def run(seconds, wl, wr, arm_target=None, finger_target=None, snap=None):
        n = int(seconds / dt)
        for k in range(n):
            vel = torch.tensor([[wl] * 3 + [wr] * 3], device=sim.device)
            cmd.set_velocity_index(value=vel, joint_ids=wheels)
            tgt = robot.data.default_joint_pos.torch[:, hold].clone()
            if arm_target is not None:
                tgt[:, : len(arm)] = torch.tensor([arm_target], device=sim.device)
            if finger_target is not None:
                tgt[:, len(arm):] = finger_target
            cmd.set_position_index(value=tgt, joint_ids=hold)
            robot.write_data_to_sim()
            sim.step()
            robot.update(dt)
            if cam is not None:
                cam.update(dt)
        if cam is not None and snap:
            p = robot.data.root_pos_w.torch[0].tolist()
            cam.set_world_poses_from_view(torch.tensor([[p[0] + 0.9, p[1] - 0.9, 0.7]], device=sim.device),
                                          torch.tensor([[p[0], p[1], 0.15]], device=sim.device))
            for _ in range(6):
                sim.step()
                cam.update(dt)
            rgb = cam.data.output["rgb"][0].cpu().numpy()
            os.makedirs(os.path.join(HERE, "img"), exist_ok=True)
            from PIL import Image

            Image.fromarray(rgb[..., :3]).save(os.path.join(HERE, "img", f"sim_{snap}.png"))
            L(f"그림 img/sim_{snap}.png")

    def state():
        d = robot.data
        return dict(pos=d.root_pos_w.torch[0].tolist(), heading=float(d.heading_w.torch[0]),
                    grav=d.projected_gravity_b.torch[0].tolist(), lin_vel_b=d.root_lin_vel_b.torch[0].tolist(),
                    ang_vel_b=d.root_ang_vel_b.torch[0].tolist(), q=d.joint_pos.torch[0].tolist(), qd=d.joint_vel.torch[0].tolist())

    # 1. 가만히
    run(2.0, 0.0, 0.0, snap="rest")
    s0 = state()
    h_exp = _base_height()
    res["rest"] = dict(base_z=s0["pos"][2], base_z_expected=h_exp, tilt_deg=math.degrees(math.acos(max(-1.0, min(1.0, -s0["grav"][2])))),
                       arm_sag_rad=[s0["q"][i] for i in arm], finite=all(math.isfinite(x) for x in s0["pos"] + s0["q"]))
    L(f"가만히 2 s: 차체 높이 {s0['pos'][2]:.4f} m (URDF {h_exp:.4f}), 기울기 {res['rest']['tilt_deg']:.2f}°, "
      f"팔 처짐 {[round(x, 4) for x in res['rest']['arm_sag_rad']]} rad")
    # 2. 직진
    w = 5.0
    p0, h0 = s0["pos"], s0["heading"]
    run(3.0, w, w, snap="forward")
    s1 = state()
    dx, dy = s1["pos"][0] - p0[0], s1["pos"][1] - p0[1]
    fwd = dx * math.cos(h0) + dy * math.sin(h0)
    side = -dx * math.sin(h0) + dy * math.cos(h0)
    res["forward"] = dict(wheel_rad_s=w, seconds=3.0, forward_m=fwd, side_m=side, expected_m=w * WHEEL_RADIUS * 3.0,
                          speed_end=s1["lin_vel_b"][0], heading_change_deg=math.degrees(s1["heading"] - h0))
    L(f"직진 3 s (바퀴 {w} rad/s): 앞 {fwd:.3f} m (미끄럼 없으면 {w * WHEEL_RADIUS * 3:.3f}), 옆 {side:.3f} m, 끝 속도 {s1['lin_vel_b'][0]:.3f} m/s, "
          f"방향 변화 {res['forward']['heading_change_deg']:.2f}°")
    # 3. 제자리 회전
    h1 = s1["heading"]
    run(3.0, -4.0, 4.0, snap="turn")
    s2 = state()
    dh = math.degrees(math.atan2(math.sin(s2["heading"] - h1), math.cos(s2["heading"] - h1)))
    res["turn"] = dict(left=-4.0, right=4.0, seconds=3.0, yaw_rate_end_deg_s=math.degrees(s2["ang_vel_b"][2]), heading_change_deg=dh,
                       drift_m=math.dist(s2["pos"][:2], s1["pos"][:2]))
    L(f"제자리 회전 3 s (좌 -4 / 우 +4 rad/s): 끝 요 각속도 {res['turn']['yaw_rate_end_deg_s']:.1f} °/s, 방향 변화 {dh:.1f}° (마지막 바퀴), "
      f"제자리에서 벗어남 {res['turn']['drift_m']:.3f} m")
    # 4. 팔·손목·집게
    tgt = [0.6, 0.4, -0.3, 0.5, 1.0]
    run(2.5, 0.0, 0.0, arm_target=tgt, finger_target=GRIPPER_CLOSED, snap="arm")
    s3 = state()
    err = [s3["q"][i] - t for i, t in zip(arm, tgt)]
    ferr = [s3["q"][i] - GRIPPER_CLOSED for i in fing]
    res["arm"] = dict(target=tgt, error_rad=err, finger_target=GRIPPER_CLOSED, finger_error_m=ferr,
                      tilt_deg=math.degrees(math.acos(max(-1.0, min(1.0, -s3["grav"][2])))))
    L(f"팔 목표 {tgt}: 오차 {[round(e, 4) for e in err]} rad, 손가락 닫힘 {GRIPPER_CLOSED} m 오차 {[round(e, 4) for e in ferr]}, 차체 기울기 {res['arm']['tilt_deg']:.2f}°")
    ok = (res["rest"]["finite"] and abs(res["rest"]["base_z"] - h_exp) < 0.01 and res["rest"]["tilt_deg"] < 3.0
          and res["forward"]["forward_m"] > 0.5 * res["forward"]["expected_m"] and abs(res["turn"]["heading_change_deg"]) > 20
          and max(abs(e) for e in err) < 0.2 and res["arm"]["tilt_deg"] < 10)
    res["ok"] = ok
    with open(os.path.join(HERE, "sim_check.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    L(f"종합: {'통과' if ok else '확인 필요'}")
    L("완료")


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback

        L(traceback.format_exc())
    finally:
        LOG.close()
        simulation_app.close()

"""TeamRobot USD 물리 확인 (Isaac Sim 6.1 / Isaac Lab 3.0, 창 없이, 로봇 1대).

    ~/pa-course/IsaacLab-6.1/.venv/bin/python sim_check.py [--image] [--mu 0.6] [--lidar]

순서: 2 s 가만히 (6바퀴 접지, 차체 높이·기울기, 팔 처짐) -> 3 s 직진 (바퀴 5 rad/s) -> 3 s 제자리 회전 (좌 -4 / 우 +4 rad/s)
-> 2 s 팔·손목·집게 목표 위치. 결과 sim_check.json, sim_check.log (+ --image 면 img/sim_*.png, 카메라 렌더링이라 VRAM 더 씀).
--mu: 바닥·로봇 마찰 (정지 = 미끄럼) 을 robot_params.json 대신 이 값으로 -> sim_check_mu<값>.json. 바닥 마찰은 잴 방법이 없어
      값을 바꿔 가며 실물과 비교 (회전 각속도·바퀴 토크). run_isaac.sh mu 0.4 0.6 0.8 1.0 이 여러 값을 차례로 돌림.
--lidar: LDS-03 2대 (URDF 위치, 뒤집음) 를 레이캐스터로 달고 둘레에 상자 4개를 놓아 한 바퀴 스캔 -> lidar_scan.json, img/lidar_scan.png
"""

import argparse
import json
import math
import os

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="TeamRobot 물리 확인")
parser.add_argument("--image", action="store_true", help="카메라 1대로 장면 그림 저장 (렌더링 켬)")
parser.add_argument("--mu", type=float, default=None, help="바닥·로봇 마찰 (정지 = 미끄럼). 없으면 robot_params.json")
parser.add_argument("--lidar", action="store_true", help="LDS-03 2대 레이캐스트 확인")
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
    ARM_JOINTS, FINGER_JOINTS, FLOOR_MATERIAL, GRIPPER_CLOSED, PARAMS, TEAMROBOT_CFG, WHEEL_JOINTS_LEFT, WHEEL_JOINTS_RIGHT, WHEEL_RADIUS,
    _base_height,
)

HERE = os.path.dirname(os.path.abspath(__file__))
TAG = "" if args_cli.mu is None else f"_mu{args_cli.mu:g}"
if args_cli.mu is not None:
    FLOOR_MATERIAL = FLOOR_MATERIAL.replace(static_friction=args_cli.mu, dynamic_friction=args_cli.mu)
LOG = open(os.path.join(HERE, f"sim_check{TAG}.log"), "w", encoding="utf-8")


def L(*a):
    s = " ".join(str(x) for x in a)
    print("[TeamRobot]", s)
    LOG.write(s + "\n")
    LOG.flush()


# --lidar: 로봇 둘레 상자 (월드 x 앞, y 왼쪽, 처음 자세 기준). 높이 0.25 (팔 아래, 스캔면 0.105 위). 옆 상자는 벽 사각이라 안 보여야 정상
OBST = [("front", (1.3, 0.0), (0.2, 0.6, 0.25)), ("rear", (-1.0, 0.2), (0.2, 0.8, 0.25)), ("left", (0.0, 0.8), (0.6, 0.2, 0.25)),
        ("right", (0.0, -1.2), (0.8, 0.2, 0.25)), ("front_left", (0.75, 0.75), (0.25, 0.25, 0.25))]


def setup_lidars():
    from isaaclab.sensors.ray_caster import MultiMeshRayCaster, MultiMeshRayCasterCfg

    from teamrobot_isaac.sensors_cfg import lds03_cfg, occluder_prims

    for nm, (x, y), size in OBST:
        c = sim_utils.MeshCuboidCfg(size=size, visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.85, 0.35, 0.2)))
        c.func(f"/World/Obstacles/{nm}", c, translation=(x, y, size[2] / 2))
    T = MultiMeshRayCasterCfg.RaycastTargetCfg
    occ = occluder_prims("/World/Robot")         # 벽·라이다 2대 겉모양 (로봇과 같이 움직임, 자기 머리는 광선 시작 반경 안)
    L(f"라이다 대상: 상자 {len(OBST)}, 차체 겉모양 {occ}")
    targets = [T(prim_expr="/World/Obstacles/[^/]+", track_mesh_transforms=False)] + [T(prim_expr=p, track_mesh_transforms=True) for p in occ]
    out = {}
    for n in ("lds03_front", "lds03_rear"):
        cfg = lds03_cfg(n, "/World/Robot", targets)
        cfg.spawn.func(cfg.prim_path, cfg.spawn)      # 센서 프레임 Xform (링크 원점, 위치는 cfg.offset) - 장면 관리자가 없으니 직접
        out[n] = MultiMeshRayCaster(cfg)
    return out


def lidar_scan(sim, robot, lidars, dt):
    """가만히 있는 로봇에서 두 LDS-03 한 바퀴: 차체 (벽·다른 라이다) 에 막힌 각도, 상자별 히트 수, 그림"""
    from isaaclab.utils.math import quat_apply

    from teamrobot_isaac.sensors_cfg import LDS03, sensor_poses

    for _ in range(3):
        sim.step()
        robot.update(dt)
    out = {}
    root = robot.data.root_pos_w.torch[0].cpu()
    yaw = float(robot.data.heading_w.torch[0])
    c, s_ = math.cos(-yaw), math.sin(-yaw)
    pts_all = {}
    poses = sensor_poses()
    rq = robot.data.root_quat_w.torch[0:1]
    raw = {}
    for n, lid in lidars.items():
        lid.update(dt, force_recompute=True)
        hits = lid.data.ray_hits_w.torch[0].cpu()
        # 라이다 스캔 중심 = 차체 원점 + 회전 x URDF 오프셋 (센서 프레임 prim 은 링크 원점, 오프셋은 광선에만 적용됨)
        off = torch.tensor([poses[n]["pos"]], device=rq.device, dtype=torch.float32)
        org = (robot.data.root_pos_w.torch[0:1] + quat_apply(rq, off))[0].cpu()
        d = torch.linalg.norm(hits - org, dim=1)
        raw[n] = dict(org=org.tolist(), d=[None if not math.isfinite(float(x)) else round(float(x), 4) for x in d],
                      hits=[[round(float(v), 4) for v in h[:2]] if math.isfinite(float(h[0])) else None for h in hits])
        ok = torch.isfinite(d) & (d <= LDS03["range_max"])
        rel = (hits - root)[:, :2]
        bx, by = c * rel[:, 0] - s_ * rel[:, 1], s_ * rel[:, 0] + c * rel[:, 1]          # 로봇 기준 (x 앞, y 왼쪽)
        robot_hit = ok & (bx.abs() < 0.16) & (by.abs() < 0.16)                            # 차체 안 (벽·다른 라이다)
        per = {}
        for nm, (x, y), size in OBST:
            m = ok & ~robot_hit & ((hits[:, 0] - x).abs() <= size[0] / 2 + 0.01) & ((hits[:, 1] - y).abs() <= size[1] / 2 + 0.01)
            per[nm] = dict(rays=int(m.sum()), min_dist_m=round(float(d[m].min()), 3) if m.any() else None)
        out[n] = dict(rays=int(len(d)), hits=int(ok.sum()), robot_blocked=int(robot_hit.sum()),
                      robot_blocked_deg=round(float(robot_hit.sum()) * LDS03["res_deg"], 1), sensor_pos_w=[round(float(v), 4) for v in org],
                      sensor_height_m=round(float(org[2]), 4), obstacles=per)
        pts_all[n] = (bx[ok & ~robot_hit].numpy(), by[ok & ~robot_hit].numpy(), bx[robot_hit].numpy(), by[robot_hit].numpy())
        L(f"{n}: 위치 {out[n]['sensor_pos_w']}, 광선 {len(d)}, 차체에 막힘 {out[n]['robot_blocked']} ({out[n]['robot_blocked_deg']}°), 상자 {per}")
    with open(os.path.join(HERE, "lidar_scan.json"), "w", encoding="utf-8") as f:
        json.dump(raw, f)
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle

        fig, ax = plt.subplots(figsize=(8, 8))
        for nm, (x, y), size in OBST:
            rx, ry = c * (x - root[0]) - s_ * (y - root[1]), s_ * (x - root[0]) + c * (y - root[1])
            ax.add_patch(Rectangle((float(rx) - size[0] / 2, float(ry) - size[1] / 2), size[0], size[1], fc="#f2b8a0", ec="#c0392b"))
            ax.text(float(rx), float(ry), nm, ha="center", va="center", fontsize=8)
        ax.add_patch(Rectangle((-0.135, -0.125), 0.27, 0.25, fill=False, ec="#555555", ls="--"))
        for n, col in (("lds03_front", "#1a9e44"), ("lds03_rear", "#2f6fe0")):
            x1, y1, x2, y2 = pts_all[n]
            ax.plot(x1, y1, ".", ms=3, color=col, label=f"{n} (물체)")
            ax.plot(x2, y2, "x", ms=3, color="#c0392b", label=f"{n} (차체에 막힘)")
            o_ = out[n]["sensor_pos_w"]
            ax.plot(c * (o_[0] - root[0]) - s_ * (o_[1] - root[1]), s_ * (o_[0] - root[0]) + c * (o_[1] - root[1]), "o", color=col)
        ax.set_aspect("equal")
        ax.set_xlim(-1.6, 1.6)
        ax.set_ylim(-1.6, 1.6)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7, loc="lower left")
        ax.set_title("LDS-03 x2 (Isaac Lab MultiMeshRayCaster) - robot frame, x forward")
        os.makedirs(os.path.join(HERE, "img"), exist_ok=True)
        fig.savefig(os.path.join(HERE, "img", "lidar_scan.png"), dpi=110)
        L("그림 img/lidar_scan.png")
    except Exception as e:  # noqa: BLE001
        L(f"라이다 그림 생략 ({e})")
    return out


def main():
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=1 / 120, device=args_cli.device, physics=PhysxCfg(),
                                                              physics_material=FLOOR_MATERIAL))
    gcfg = sim_utils.GroundPlaneCfg(physics_material=FLOOR_MATERIAL)
    gcfg.func("/World/ground", gcfg)
    lcfg = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.85, 0.85, 0.85))
    lcfg.func("/World/Light", lcfg)
    robot_cfg = TEAMROBOT_CFG.replace(prim_path="/World/Robot")
    if args_cli.mu is not None:      # 로봇 재질도 같은 값 (PhysX 기본 결합 = 평균이라 바닥만 바꾸면 반만 바뀜)
        robot_cfg.spawn.physics_material = FLOOR_MATERIAL
    robot = Articulation(robot_cfg)
    lidars = setup_lidars() if args_cli.lidar else None
    cam = None
    if args_cli.image:
        from isaaclab.sensors.camera import Camera, CameraCfg

        cam = Camera(CameraCfg(prim_path="/World/ViewCam", update_period=0, height=480, width=640, data_types=["rgb"],
                               spawn=sim_utils.PinholeCameraCfg(focal_length=18.0, clipping_range=(0.05, 50.0))))
    sim.reset()
    dt = sim.get_physics_dt()
    L(f"바닥·로봇 마찰 ({'--mu' if args_cli.mu is not None else 'robot_params.json'}): 정지 {FLOOR_MATERIAL.static_friction}, 미끄럼 {FLOOR_MATERIAL.dynamic_friction}")
    A = PARAMS["actuators"]
    L(f"구동기 (robot_params.json): 바퀴 감쇠 {A['wheel_damping']}, 팔 강성 {A['arm_stiffness']} / 감쇠 {A['arm_damping']}, armature 바퀴 {A['wheel_armature']} / 팔 {A['arm_armature']}")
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

    eff_log = []

    def run(seconds, wl, wr, arm_target=None, finger_target=None, snap=None):
        n = int(seconds / dt)
        eff_log.clear()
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
            if k >= n // 2:            # 뒤 절반: 바퀴 토크 (구동기 추정값 = 감쇠 x 속도 오차, 한계 3 N·m) 와 속도
                eff_log.append((robot.actuators.applied_effort.torch[0, wheels].abs().mean().item(),
                                robot.data.joint_vel.torch[0, wheels].abs().mean().item()))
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
    if lidars is not None:
        res["lidar"] = lidar_scan(sim, robot, lidars, dt)
    # 2. 직진
    w = 5.0
    p0, h0 = s0["pos"], s0["heading"]
    run(3.0, w, w, snap="forward")
    s1 = state()
    dx, dy = s1["pos"][0] - p0[0], s1["pos"][1] - p0[1]
    fwd = dx * math.cos(h0) + dy * math.sin(h0)
    side = -dx * math.sin(h0) + dy * math.cos(h0)
    res["forward"] = dict(wheel_rad_s=w, seconds=3.0, forward_m=fwd, side_m=side, expected_m=w * WHEEL_RADIUS * 3.0,
                          speed_end=s1["lin_vel_b"][0], heading_change_deg=math.degrees(s1["heading"] - h0),
                          wheel_effort_nm=sum(e for e, _ in eff_log) / len(eff_log), wheel_speed=sum(v for _, v in eff_log) / len(eff_log))
    L(f"직진 3 s (바퀴 {w} rad/s): 앞 {fwd:.3f} m (미끄럼 없으면 {w * WHEEL_RADIUS * 3:.3f}), 옆 {side:.3f} m, 끝 속도 {s1['lin_vel_b'][0]:.3f} m/s, "
          f"방향 변화 {res['forward']['heading_change_deg']:.2f}°")
    # 3. 제자리 회전
    h1 = s1["heading"]
    run(3.0, -4.0, 4.0, snap="turn")
    s2 = state()
    dh = math.degrees(math.atan2(math.sin(s2["heading"] - h1), math.cos(s2["heading"] - h1)))
    res["turn"] = dict(left=-4.0, right=4.0, seconds=3.0, yaw_rate_end_deg_s=math.degrees(s2["ang_vel_b"][2]), heading_change_deg=dh,
                       drift_m=math.dist(s2["pos"][:2], s1["pos"][:2]),
                       wheel_effort_nm=sum(e for e, _ in eff_log) / len(eff_log), wheel_speed=sum(v for _, v in eff_log) / len(eff_log))
    L(f"   바퀴 토크 평균 (뒤 1.5 s, 구동기 추정) 직진 {res['forward']['wheel_effort_nm']:.3f} / 회전 {res['turn']['wheel_effort_nm']:.3f} N·m, "
      f"바퀴 속도 평균 직진 {res['forward']['wheel_speed']:.2f} / 회전 {res['turn']['wheel_speed']:.2f} rad/s (명령 5 / 4)")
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
    res["mu"] = FLOOR_MATERIAL.static_friction
    with open(os.path.join(HERE, f"sim_check{TAG}.json"), "w", encoding="utf-8") as f:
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

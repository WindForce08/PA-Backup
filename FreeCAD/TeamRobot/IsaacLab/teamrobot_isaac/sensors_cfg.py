"""TeamRobot 센서 위치 (URDF 보고서) + LDS-03 2D 라이다 레이캐스터 설정 (Isaac Lab 3.0).

USD 변환은 고정 관절 (센서 기준 좌표) 을 부모 링크에 합치므로, 센서 위치는 ``../URDF/urdf_report.json`` 의 ``sensors``
(부모 링크 기준 xyz, rpy) 에서 읽는다. 라이다·카메라를 과제 환경에 붙일 때 이 값을 쓴다.

LDS-03 (ROBOTIS, 360°, 0.9°, 0.05 ~ 12 m, 10 Hz) 는 윗판 아래에 뒤집어 달려 있다 (URDF 좌표 z 가 아래).
광선 시작점을 라이다 머리 바깥 (``start_radius``) 으로 밀어 자기 몸은 맞히지 않고, 차체 벽·다른 라이다·주변 물체는 맞힌다.
"""

from __future__ import annotations

import json
import math
import os
from collections.abc import Callable

import torch

from isaaclab.sensors.ray_caster import MultiMeshRayCasterCfg, patterns
from isaaclab.utils import configclass
from isaaclab.utils.math import quat_apply

HERE = os.path.dirname(os.path.abspath(__file__))
URDF_REPORT = os.path.join(HERE, "..", "..", "URDF", "urdf_report.json")
LDS03 = dict(range_min=0.05, range_max=12.0, res_deg=0.9, rate_hz=10.0, start_radius=0.025)


def quat_xyzw_from_rpy(r: float, p: float, y: float) -> tuple[float, float, float, float]:
    """URDF rpy (고정 축 X -> Y -> Z) -> 쿼터니언 (x, y, z, w)"""
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def link_prim(robot_prim: str, link: str) -> str:
    """USD 안 링크 prim (URDF 가져오기 3.0: <로봇>/Geometry/<부모 링크>/.../<링크>). base_link 만 바로 아래"""
    return f"{robot_prim}/Geometry/{link}"


def occluder_prims(robot_prim: str, parts=("SideWall_L", "SideWall_R", "LDS03_Front", "LDS03_Rear")) -> list[str]:
    """스캔면에 걸리는 차체 겉모양 메쉬 prim (URDF 보고서의 base_link 색 묶음에서 부품 이름으로 찾음): 벽, 라이다 2대"""
    with open(URDF_REPORT, encoding="utf-8") as f:
        vis = json.load(f)["links"]["base_link"]["visual"]
    names = [os.path.splitext(os.path.basename(v["file"]))[0] for v in vis if any(p in v["names"] for p in parts)]
    return [f"{link_prim(robot_prim, 'base_link')}/{n}" for n in names]


def sensor_poses() -> dict:
    """{센서 이름: dict(parent, pos (m), quat (x, y, z, w), model)} - URDF 보고서에서"""
    with open(URDF_REPORT, encoding="utf-8") as f:
        sens = json.load(f)["sensors"]
    return {n: dict(parent=s["parent"], pos=tuple(s["xyz"]), quat=quat_xyzw_from_rpy(*s["rpy"]), model=s["model"]) for n, s in sens.items()}


def ring_lidar_pattern(cfg: RingLidarPatternCfg, device: str) -> tuple[torch.Tensor, torch.Tensor]:
    """2D 라이다 광선: 시작점을 원점에서 ``start_radius`` 만큼 광선 방향으로 (라이다 머리 바깥).
    Isaac Lab 3.0 레이캐스터는 센서 오프셋 회전을 광선 방향에만 적용하고 시작점에는 위치만 더하므로,
    시작점은 여기서 같은 회전 (``start_rot`` = 오프셋 회전) 으로 미리 돌려 둔다 (뒤집은 라이다에서 옆 광선이 머리를 지나가지 않게)"""
    starts, dirs = patterns.lidar_pattern(cfg, device)
    q = torch.tensor([cfg.start_rot], device=dirs.device, dtype=dirs.dtype).repeat(len(dirs), 1)
    return starts + quat_apply(q, dirs) * cfg.start_radius, dirs


@configclass
class RingLidarPatternCfg(patterns.LidarPatternCfg):
    func: Callable = ring_lidar_pattern
    start_radius: float = LDS03["start_radius"]
    start_rot: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)


def lds03_cfg(name: str, robot_prim: str, targets: list) -> MultiMeshRayCasterCfg:
    """LDS-03 한 대 (``name`` = 'lds03_front' | 'lds03_rear'). 거리 = 히트까지 + start_radius.
    robot_prim: 로봇 루트 prim (예: '/World/Robot', '{ENV_REGEX_NS}/Robot'), targets: 광선이 맞힐 메쉬 prim (정규식 또는 RaycastTargetCfg)"""
    s = sensor_poses()[name]
    return MultiMeshRayCasterCfg(
        prim_path=f"{link_prim(robot_prim, s['parent'])}/{name}",
        update_period=1.0 / LDS03["rate_hz"],
        offset=MultiMeshRayCasterCfg.OffsetCfg(pos=s["pos"], rot=s["quat"]),
        ray_alignment="base",
        pattern_cfg=RingLidarPatternCfg(channels=1, vertical_fov_range=(0.0, 0.0), horizontal_fov_range=(-180.0, 180.0),
                                        horizontal_res=LDS03["res_deg"], start_rot=s["quat"]),
        max_distance=LDS03["range_max"],
        mesh_prim_paths=targets,
        debug_vis=False,
    )

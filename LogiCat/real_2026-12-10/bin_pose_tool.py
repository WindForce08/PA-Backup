#!/usr/bin/env python3
"""함 태그를 읽어 maze yaml 의 bin_poses 줄을 만든다 — 2026-12-10. 로봇은 움직이지 않는다 (팔은 자세만).

조건: Pi bringup + 위치 추정(loc) + PC control_master + detect_server 가 떠 있고 /amcl_pose 가 맞아야 한다.
로봇을 함들이 보이는 자리(예: 마지막 viewpoint)에 두고 실행한다.

  python3 bin_pose_tool.py                 # 팔 bin_look 자세 → /detect(태그) 3번 → 평균 → bin_poses 줄 출력
  python3 bin_pose_tool.py --pose observe  # 관측 자세로 (카메라가 더 아래를 봄)
  python3 bin_pose_tool.py --joint1 30     # 팔을 옆으로 돌려서 (도)
  python3 bin_pose_tool.py --keep          # 팔을 움직이지 않음
  python3 bin_pose_tool.py --stay          # 끝나도 팔을 drive 자세로 되돌리지 않음 (기본은 되돌림)

출력: 태그마다 map 좌표 (x, y), 태그가 바라보는 방향, 놓을 때 로봇이 볼 방향(= 태그 방향 + 180°), 그리고
      'bin_poses: [x, y, yaw, ...]' (30 캔, 31 플라스틱, 32 종이 순). 여러 자리에서 읽으면 줄을 합쳐서 쓴다.
"""
import argparse, math, sys, time
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PointStamped
from logicat_interfaces.action import Detect
from logicat_interfaces.msg import ArmGoal, ArmStatus
from tf2_ros import Buffer, TransformListener

ap = argparse.ArgumentParser()
ap.add_argument('--pose', default='bin_look'); ap.add_argument('--joint1', type=float, default=None)
ap.add_argument('--keep', action='store_true'); ap.add_argument('--stay', action='store_true', help='끝나도 팔을 되돌리지 않음'); ap.add_argument('--n', type=int, default=3)
a = ap.parse_args()
NAME = {30: '캔', 31: '플라스틱', 32: '종이'}

rclpy.init(); n = Node('bin_pose_tool'); buf = Buffer(); TransformListener(buf, n)
det = ActionClient(n, Detect, 'detect')
sq = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST)
arm_pub = n.create_publisher(ArmGoal, '/arm/goal', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
arm_st = {}
n.create_subscription(ArmStatus, '/arm/status', lambda m: arm_st.__setitem__(m.id, m), sq)


def spin(sec):
    t = time.time()
    while time.time() - t < sec:
        rclpy.spin_once(n, timeout_sec=0.02)


if not det.wait_for_server(timeout_sec=10):
    sys.exit('/detect 서버 없음')
# AMCL은 map->odom 을 1.0 s 앞당겨 4 Hz로 보낸다: 켜자마자는 버퍼에 겹치는 구간이 없어 'extrapolation' (15:3x).
spin(3.0)
err = None
for _ in range(5):
    try:
        tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        break
    except Exception as e:  # noqa: BLE001
        err = e; spin(0.5)
else:
    sys.exit(f'map -> base_footprint 없음 (위치 추정이 떠 있나?): {err}')
q = tf.transform.rotation
print(f"로봇 map 위치 x {tf.transform.translation.x:+.3f} y {tf.transform.translation.y:+.3f} "
      f"yaw {math.degrees(2*math.atan2(q.z, q.w)):+.1f}°")

def move_arm(pose, joint1_deg=None):
    """control_master /arm/goal POSE. 성공하면 True."""
    gid = int(time.time() * 10) % 1000000 * 10 + 9
    g = ArmGoal(id=gid, mode=ArmGoal.POSE, pose_name=pose,
                joint1=float('nan') if joint1_deg is None else math.radians(joint1_deg))
    t0 = time.time()
    while arm_pub.get_subscription_count() == 0 and time.time() - t0 < 5:
        spin(0.1)
    arm_pub.publish(g); print(f'팔 {pose}' + (f' joint1 {joint1_deg}°' if joint1_deg is not None else '') + ' …', flush=True)
    while time.time() - t0 < 20 and (gid not in arm_st or arm_st[gid].state == 0):
        spin(0.05)
    if gid not in arm_st or arm_st[gid].state != 1:
        return False
    spin(1.0)   # 팔 도착은 성공 보고보다 0.3-0.4 s 늦음
    return True


def arm_back():
    # 15:4x: 끝나면 팔을 시작 자세(drive = observe)로 되돌린다. 안 그러면 bin_look·joint1 돌린 채로 남아 미션 시작 자세가 어긋남.
    if not a.keep and not a.stay:
        if not move_arm('drive'):
            print('팔을 drive 자세로 못 되돌림: control_master 확인')


if not a.keep:
    if not move_arm(a.pose, a.joint1):
        sys.exit('팔 자세 실패 (control_master 가 떠 있나?)')

seen = {}
for k in range(a.n):
    g = Detect.Goal(); g.detect_bins = True; g.frames = 5
    f = det.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    h = f.result()
    if h is None or not h.accepted:
        print('  /detect 거절'); continue
    r = h.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=20)
    if r.result() is None:
        print('  /detect 20 s 안에 결과 없음 (깊이 영상이 오나? watch.py 로 확인)'); h.cancel_goal_async(); continue
    res = r.result().result
    cam = res.header.frame_id
    ct = None
    for _ in range(4):
        try:
            ct = buf.lookup_transform('map', cam, rclpy.time.Time()); break
        except Exception as e:  # noqa: BLE001
            err = e; spin(0.3)
    if ct is None:
        print(f'  TF map <- {cam} 없음: {err}'); continue
    cq = ct.transform.rotation
    R = np.array([[1 - 2*(cq.y**2 + cq.z**2), 2*(cq.x*cq.y - cq.z*cq.w), 2*(cq.x*cq.z + cq.y*cq.w)],
                  [2*(cq.x*cq.y + cq.z*cq.w), 1 - 2*(cq.x**2 + cq.z**2), 2*(cq.y*cq.z - cq.x*cq.w)],
                  [2*(cq.x*cq.z - cq.y*cq.w), 2*(cq.y*cq.z + cq.x*cq.w), 1 - 2*(cq.x**2 + cq.y**2)]])
    fwd = R @ np.array([0.0, 0.0, 1.0]); cam_yaw = math.atan2(fwd[1], fwd[0])   # 카메라 앞 방향 (map, 바닥에 투영)
    tags = [d for d in res.detections if d.object_class == 'bin_tag']
    print(f'  {k+1}회: 태그 {sorted(d.tag_id for d in tags) or "없음"}')
    for d in tags:
        p = np.array([d.position.x, d.position.y, d.position.z])
        t = R @ p + np.array([ct.transform.translation.x, ct.transform.translation.y, ct.transform.translation.z])
        face = cam_yaw + d.yaw
        seen.setdefault(d.tag_id, []).append((t[0], t[1], math.cos(face), math.sin(face), float(np.linalg.norm(p))))
    spin(0.3)

arm_back()
if not seen:
    sys.exit('태그를 하나도 못 읽음: 자리·팔 자세(--pose observe, --joint1)를 바꿔 다시')
out = []
print('\n태그   map x   map y   태그가 보는 방향  놓을 때 로봇 방향  거리  읽은 수')
for tid in sorted(seen):
    v = np.array(seen[tid]); x, y = v[:, 0].mean(), v[:, 1].mean()
    face = math.degrees(math.atan2(v[:, 3].mean(), v[:, 2].mean()))
    robot = (face + 180 + 180) % 360 - 180
    sx = max(v[:, 0].std(), v[:, 1].std())
    print(f'{tid} {NAME.get(tid, "?"):5s} {x:+.3f}  {y:+.3f}   {face:+7.1f}°          {robot:+7.1f}°      {v[:, 4].mean():.2f} m  {len(v)} (흩어짐 {sx*100:.1f} cm)')
    out.append((tid, x, y, robot))
print('\nmaze yaml 에 넣을 줄 (30·31·32 순서, 놓을 때 로봇 방향):')
print('      bin_poses: [' + ',  '.join(f'{x:.2f}, {y:.2f}, {r:.1f}' for _, x, y, r in out) + ']')
print('  * 방향은 태그 면 기준이다. 함이 벽에 나란히 있으면 벽에 수직(예: 아래쪽 벽이면 -90.0)으로 맞추는 게 낫다.')
n.destroy_node(); rclpy.shutdown()

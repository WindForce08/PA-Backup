#!/usr/bin/env python3
"""그리퍼 잡음 감지 시험 (G2 의 바탕) — 2026-12-10. 사람이 캔을 그리퍼 사이에 넣고 뺀다.

  python3 grip_test.py prep        # POSE carry → GRIP open (손 떼고)
  python3 grip_test.py grip [--watch 40]
        # GRIP close (캔이 그리퍼 사이에 있어야 함) → control 의 holding·위치 → /joint_states 를 watch 초 동안 보며
        #   미션과 같은 판정 (gripper_left_joint <= -0.003 + 0.002 이면 빈 것, 0.5 s 넘게 비면 G2) 의 바뀜을 찍는다
  python3 grip_test.py end         # GRIP open → POSE drive
"""
import argparse, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState
from logicat_interfaces.msg import ArmGoal, ArmStatus

ap = argparse.ArgumentParser(); ap.add_argument('which', choices=['prep', 'grip', 'end'])
ap.add_argument('--watch', type=float, default=40.0); a = ap.parse_args()
CLOSED, MARGIN, LOST_TIME = -0.003, 0.002, 0.5

rclpy.init(); n = Node('grip_test')
sq = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST)
pub = n.create_publisher(ArmGoal, '/arm/goal', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
st = {'arm': {}, 'g': None, 'gt': 0.0}
n.create_subscription(ArmStatus, '/arm/status', lambda m: st['arm'].__setitem__(m.id, m), sq)


def on_js(m):
    if 'gripper_left_joint' in m.name:
        st['g'] = m.position[m.name.index('gripper_left_joint')]; st['gt'] = time.time()


n.create_subscription(JointState, '/joint_states', on_js, 20)
NAMES = {0: 'RUNNING', 1: 'SUCCEEDED', 2: 'FAILED', 3: 'CANCELED'}
gid = int(time.time()) % 100000 * 10 + 3


def spin(sec):
    t = time.time()
    while time.time() - t < sec:
        rclpy.spin_once(n, timeout_sec=0.01)


def arm(label, **kw):
    global gid
    gid += 1
    g = ArmGoal(); g.id = gid; g.joint1 = float('nan')
    for k, v in kw.items():
        setattr(g, k, v)
    t0 = time.time(); pub.publish(g)
    while time.time() - t0 < 30:
        rclpy.spin_once(n, timeout_sec=0.02)
        m = st['arm'].get(gid)
        if m is not None and m.state != 0:
            print(f'{label}: {NAMES[m.state]} {time.time()-t0:.1f} s  holding {m.holding}  그리퍼 {m.gripper_position:+.4f} m', flush=True)
            return m
    print(f'{label}: 시간 초과'); return None


t0 = time.time()
while pub.get_subscription_count() == 0 or st['g'] is None:
    spin(0.2)
    if time.time() - t0 > 15:
        sys.exit('control_master 나 /joint_states 없음')
print(f'시작 그리퍼 {st["g"]:+.4f} m', flush=True)
if a.which == 'prep':
    arm('POSE carry', mode=ArmGoal.POSE, pose_name='carry')
    arm('GRIP open', mode=ArmGoal.GRIP, grip_open=True)
elif a.which == 'end':
    arm('GRIP open', mode=ArmGoal.GRIP, grip_open=True)
    arm('POSE drive', mode=ArmGoal.POSE, pose_name='drive')
else:
    m = arm('GRIP close (캔)', mode=ArmGoal.GRIP, grip_open=False)
    spin(1.0); print(f'1 s 뒤 그리퍼 {st["g"]:+.4f} m (빈 것 기준 <= {CLOSED+MARGIN:+.4f})', flush=True)
    print(f'--- {a.watch:.0f} s 동안 지켜봄: 캔을 빼 보세요', flush=True)
    t0 = time.time(); last = None; empty_since = None; g2 = False; lo = hi = st['g']; stale_max = 0.0
    while time.time() - t0 < a.watch:
        spin(0.02)
        g = st['g']; lo = min(lo, g); hi = max(hi, g); stale_max = max(stale_max, time.time() - st['gt'])
        holding = g > CLOSED + MARGIN
        if holding != last:
            print(f'{time.time()-t0:6.2f} s  {"잡음" if holding else "빈 것"}  그리퍼 {g:+.4f} m', flush=True); last = holding
        if holding:
            empty_since = None
        else:
            empty_since = empty_since or time.time()
            if not g2 and time.time() - empty_since >= LOST_TIME:
                g2 = True; print(f'{time.time()-t0:6.2f} s  → G2 판정 (빈 것 {LOST_TIME} s 넘음)', flush=True)
    print(f'그리퍼 범위 {lo:+.4f} ~ {hi:+.4f} m, /joint_states 최대 끊김 {stale_max:.2f} s', flush=True)
    m = arm('GRIP close 다시 (control 판정 확인)', mode=ArmGoal.GRIP, grip_open=False)
n.destroy_node(); rclpy.shutdown()

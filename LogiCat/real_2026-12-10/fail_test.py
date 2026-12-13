#!/usr/bin/env python3
"""체크리스트 3번: PICK·PLACE 실패 경로 (물체 없음, 기본 empty_margin 0.002) — 2026-12-10.
control_master 는 gripper.empty_margin 을 바꾸지 않고 띄운다 (holding = 그리퍼 > -0.003 + 0.002 = -0.001 m).

  PI_IP=<주소> source ~/GIT/LogiCat/real_2026-12-10/env.bash
  python3 ~/GIT/LogiCat/real_2026-12-10/fail_test.py

1 F20 못 닿음      PICK x 0.60            → FAILED F20, 팔 안 움직임
2 F21 빈 집기      observe → PICK x 0.18  → 닫은 뒤 빈 그리퍼 → 위로 빼고 FAILED F21
3 F22 빈 놓기      GRIP 닫기 → carry → PLACE bin_can → FAILED F22, 팔 안 움직임
4 참고: 열린 그리퍼 GRIP 열기 → PLACE x 0.60 (F30 기대) → PLACE bin_can (holding 이 위치만 보므로 '잡음'으로 볼 것)
끝: GRIP 열기 → POSE drive
"""
import math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from logicat_interfaces.msg import ArmGoal, ArmStatus

rclpy.init(); n = Node('fail_test')
sq = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST)
pub = n.create_publisher(ArmGoal, '/arm/goal', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
st = {'arm': {}, 'js': None}
n.create_subscription(ArmStatus, '/arm/status', lambda m: st['arm'].__setitem__(m.id, m), sq)
n.create_subscription(JointState, '/joint_states', lambda m: st.__setitem__('js', m), 10)
NAMES = {0: 'RUNNING', 1: 'SUCCEEDED', 2: 'FAILED', 3: 'CANCELED'}
gid = int(time.time()) % 100000 * 10 + 7
res = []


def spin(sec):
    t = time.time()
    while time.time() - t < sec:
        rclpy.spin_once(n, timeout_sec=0.02)


def jv():
    d = dict(zip(st['js'].name, st['js'].position))
    return [d.get(j, float('nan')) for j in ('joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint')]


def fj(v):
    return '[' + ', '.join(f'{x:+.3f}' for x in v[:4]) + f'] grip {v[4]:+.4f}'


def target(x, y=0.0, z=0.0):
    p = PointStamped(); p.header.frame_id = 'base_link'; p.point.x, p.point.y, p.point.z = x, y, z
    return p


def arm(label, expect=None, **kw):
    """expect: None = SUCCEEDED, 'F21' 등 = FAILED 와 그 코드."""
    global gid
    gid += 1
    g = ArmGoal(); g.id = gid; g.joint1 = float('nan')
    for k, v in kw.items():
        setattr(g, k, v)
    j0 = jv(); t0 = time.time(); phases = []
    print(f'== {label} (id {gid})', flush=True)
    pub.publish(g)
    m = None
    while time.time() - t0 < 40:
        rclpy.spin_once(n, timeout_sec=0.02)
        m = st['arm'].get(gid)
        if m is not None and m.phase and (not phases or phases[-1] != m.phase):
            phases.append(m.phase)
        if m is not None and m.state != 0:
            break
    spin(0.5); j1 = jv()
    if m is None or m.state == 0:
        print('   → 시간 초과'); ok = False
    else:
        code = m.fault.code if m.fault.code else ''
        moved = max(abs(a - b) for a, b in zip(j0[:4], j1[:4]))
        print(f"   → {NAMES[m.state]} ({time.time()-t0-0.5:.1f} s) holding {m.holding}"
              + (f" fault {code} '{m.fault.detail}'" if code else '') + f"  단계 {' → '.join(phases)}")
        print(f'   관절 {fj(j1)}  (팔 최대 변화 {math.degrees(moved):.1f}°)')
        ok = (m.state == 1) if expect is None else (m.state == 2 and code == expect)
    if expect is not None or label.startswith('참고'):
        res.append((label.split(' ')[0], ok))
    return m


t0 = time.time()
while pub.get_subscription_count() == 0 or st['js'] is None:
    spin(0.2)
    if time.time() - t0 > 15:
        sys.exit('control_master 나 /joint_states 없음')
print(f'시작 {fj(jv())}')
try:
    arm('준비 POSE observe', mode=ArmGoal.POSE, pose_name='observe')
    arm('F20 PICK x 0.60 (못 닿음)', 'F20', mode=ArmGoal.PICK, target=target(0.60, 0.0, 0.06), object_class='can',
        object_height=0.12)
    arm('F21 PICK x 0.18 h 0.12 (빈 집기)', 'F21', mode=ArmGoal.PICK, target=target(0.18, 0.0, 0.06), object_class='can',
        object_height=0.12)
    arm('준비 GRIP 닫기', mode=ArmGoal.GRIP, grip_open=False)
    arm('준비 POSE carry', mode=ArmGoal.POSE, pose_name='carry')
    arm('F22 PLACE bin_can (빈 그리퍼 닫힘)', 'F22', mode=ArmGoal.PLACE, target=target(0.20), bin_class='bin_can')
    arm('준비 GRIP 열기', mode=ArmGoal.GRIP, grip_open=True)
    arm('F30 PLACE x 0.60 (열린 그리퍼, 못 닿음)', 'F30', mode=ArmGoal.PLACE, target=target(0.60), bin_class='bin_can')
    arm('참고 PLACE bin_can (열린 빈 그리퍼: F22 가 나는지)', None, mode=ArmGoal.PLACE, target=target(0.20), bin_class='bin_can')
except KeyboardInterrupt:
    print('Ctrl+C')
finally:
    arm('끝 GRIP 열기', mode=ArmGoal.GRIP, grip_open=True)
    arm('끝 POSE drive', mode=ArmGoal.POSE, pose_name='drive')
    print('\n결과: ' + '  '.join(f"{k} {'기대대로' if v else '다름'}" for k, v in res))
    n.destroy_node(); rclpy.shutdown()

#!/usr/bin/env python3
"""주행·PICK·PLACE 행동 시험 (물체 없음, 바퀴 떠 있음) — 2026-12-10.
control_master 에 /arm/goal·/track/goal 을 하나씩 보내고 /arm/status·/track/status 끝 상태를 기다린다.

  PI_IP=<주소> source ~/GIT/LogiCat/real_2026-12-10/env.bash
  python3 ~/GIT/LogiCat/real_2026-12-10/behavior_test.py arm      # 팔: observe → PICK → carry → bin_look → PLACE(함) → drive
  python3 ~/GIT/LogiCat/real_2026-12-10/behavior_test.py floor    # 팔: PICK → carry → PLACE(바닥) → drive
  python3 ~/GIT/LogiCat/real_2026-12-10/behavior_test.py drive    # 바퀴: STRAIGHT +0.20, SPIN +90°, SPIN -90°, STRAIGHT -0.10, NORMAL 0.30 m
  옵션: --frame map|odom (NORMAL 경로 좌표계, 기본 map = 미로 control 기본값), --x 0.18 --y 0.0 --h 0.12 (PICK 물체 중심·높이), --px 0.20 (PLACE 놓는 점 x), --step (단계마다 Enter)

control_master 는 시험용 값으로 띄운다 (오늘_순서.md 참고): frames.map:=odom, topics.cmd_vel:=/cmd_vel,
gripper.empty_margin:=-0.01 (빈 그리퍼도 '잡음'으로 봄), longitudinal.v_normal:=0.08.
Ctrl+C: STOP 을 보내고 끝낸다.
"""
import argparse, math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from logicat_interfaces.msg import ArmGoal, ArmStatus, TrackGoal, TrackStatus

ap = argparse.ArgumentParser()
ap.add_argument('which', choices=['arm', 'floor', 'drive'])
ap.add_argument('--x', type=float, default=0.18); ap.add_argument('--y', type=float, default=0.0)
ap.add_argument('--h', type=float, default=0.12); ap.add_argument('--px', type=float, default=0.20)
ap.add_argument('--step', action='store_true')
ap.add_argument('--frame', choices=['map', 'odom'], default='map',
                help='NORMAL 경로 좌표계 = control_master frames.map (미로 기본 map, 박스 시험 덮어쓰기는 odom)')
a = ap.parse_args()

rclpy.init(); n = Node('behavior_test')
from tf2_ros import Buffer, TransformListener
tfbuf = Buffer(); tfl = TransformListener(tfbuf, n)
status_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        history=HistoryPolicy.KEEP_LAST)
goal_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
arm_pub = n.create_publisher(ArmGoal, '/arm/goal', goal_qos)
trk_pub = n.create_publisher(TrackGoal, '/track/goal', goal_qos)
st = {'arm': {}, 'trk': {}, 'js': None, 'odom': None}
n.create_subscription(ArmStatus, '/arm/status', lambda m: st['arm'].__setitem__(m.id, m), status_qos)
n.create_subscription(TrackStatus, '/track/status', lambda m: st['trk'].__setitem__(m.id, m), status_qos)
n.create_subscription(JointState, '/joint_states', lambda m: st.__setitem__('js', m), 10)
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('odom', m), 10)
NAMES = {0: 'RUNNING', 1: 'SUCCEEDED', 2: 'FAILED', 3: 'CANCELED'}
gid = int(time.time()) % 100000 * 10


def spin(sec):
    t = time.time()
    while time.time() - t < sec:
        rclpy.spin_once(n, timeout_sec=0.02)


def joints():
    js = st['js']
    if js is None:
        return '?'
    d = dict(zip(js.name, js.position))
    return '[' + ', '.join(f"{d.get(j, float('nan')):+.3f}" for j in ('joint1', 'joint2', 'joint3', 'joint4')) + \
        f"] grip {d.get('gripper_left_joint', float('nan')):+.4f}"


def odom():
    o = st['odom']
    if o is None:
        return '?'
    q = o.pose.pose.orientation
    return f"x {o.pose.pose.position.x:+.3f} y {o.pose.pose.position.y:+.3f} yaw {math.degrees(2*math.atan2(q.z, q.w)):+.1f}°"


def wait(kind, i, label, timeout=60.0):
    t0 = time.time(); phases = []
    while time.time() - t0 < timeout:
        rclpy.spin_once(n, timeout_sec=0.02)
        m = st[kind].get(i)
        if m is None:
            continue
        ph = getattr(m, 'phase', None)
        if ph and (not phases or phases[-1] != ph):
            phases.append(ph)
        if m.state != 0:
            extra = ''
            if kind == 'arm':
                f = m.fault
                code = getattr(f, 'code', '') or ''
                extra = f" holding {m.holding} grip {m.gripper_position:+.4f}" + (f" fault {code} {getattr(f, 'detail', '')}" if code else '')
            else:
                extra = f" error {m.error_code}" if m.error_code else ''
            print(f"   → {NAMES.get(m.state, m.state)} ({time.time()-t0:.1f} s){extra}" + (f"  단계 {' → '.join(phases)}" if phases else ''))
            return m.state == 1
    print(f"   → 시간 초과 {timeout:.0f} s (상태 {'없음' if i not in st[kind] else NAMES.get(st[kind][i].state)})")
    return False


def arm(label, **kw):
    global gid
    gid += 1
    g = ArmGoal(); g.id = gid; g.joint1 = float('nan')
    for k, v in kw.items():
        setattr(g, k, v)
    if a.step:
        input(f"[Enter] {label}")
    print(f"== 팔 {label} (id {gid})", flush=True)
    arm_pub.publish(g)
    ok = wait('arm', gid, label)
    spin(0.5); print(f"   관절 {joints()}")
    return ok


def track(label, **kw):
    global gid
    gid += 1
    g = TrackGoal(); g.id = gid
    for k, v in kw.items():
        setattr(g, k, v)
    if a.step:
        input(f"[Enter] {label}")
    print(f"== 주행 {label} (id {gid})  시작 odom {odom()}", flush=True)
    trk_pub.publish(g)
    ok = wait('trk', gid, label)
    spin(0.5); print(f"   끝 odom {odom()}")
    return ok


def target(x, y, z=0.0):
    from geometry_msgs.msg import PointStamped
    p = PointStamped(); p.header.frame_id = 'base_link'; p.point.x, p.point.y, p.point.z = x, y, z
    return p


def stop_all():
    global gid
    gid += 1; arm_pub.publish(ArmGoal(id=gid, mode=ArmGoal.STOP, joint1=float('nan')))
    gid += 1; trk_pub.publish(TrackGoal(id=gid, mode=TrackGoal.STOP))
    spin(0.5)


print('control_master 기다리는 중 (/arm/goal 구독자)', flush=True)
t0 = time.time()
while arm_pub.get_subscription_count() == 0 or st['js'] is None:
    spin(0.2)
    if time.time() - t0 > 15:
        sys.exit('control_master 나 /joint_states 가 없음')
print(f"시작 관절 {joints()}  odom {odom()}")
try:
    if a.which in ('arm', 'floor'):
        steps = [
            ('POSE observe', dict(mode=ArmGoal.POSE, pose_name='observe')),
            (f'PICK x {a.x} y {a.y} h {a.h} (그립 높이 {a.h*0.7:.3f} m)',
             dict(mode=ArmGoal.PICK, target=target(a.x, a.y, a.h / 2), object_class='can', object_height=a.h)),
            ('POSE carry', dict(mode=ArmGoal.POSE, pose_name='carry')),
        ]
        if a.which == 'arm':
            steps += [('POSE bin_look', dict(mode=ArmGoal.POSE, pose_name='bin_look')),
                      (f'PLACE bin_can x {a.px}', dict(mode=ArmGoal.PLACE, target=target(a.px, 0.0), bin_class='bin_can'))]
        else:
            steps += [(f'PLACE floor x {a.px}', dict(mode=ArmGoal.PLACE, target=target(a.px, 0.0), bin_class='floor'))]
        steps += [('POSE drive', dict(mode=ArmGoal.POSE, pose_name='drive'))]
        for label, kw in steps:
            if not arm(label, **kw):
                print('** 실패: 여기서 멈춤 (팔을 drive 로 돌려 놓음)'); arm('POSE drive (복구)', mode=ArmGoal.POSE, pose_name='drive'); break
    else:
        track('STRAIGHT +0.20 m', mode=TrackGoal.STRAIGHT, distance=0.20)
        track('SPIN +90°', mode=TrackGoal.SPIN, angle=math.pi / 2)
        track('SPIN -90°', mode=TrackGoal.SPIN, angle=-math.pi / 2)
        track('STRAIGHT -0.10 m', mode=TrackGoal.STRAIGHT, distance=-0.10)
        spin(1.0)
        tf = tfbuf.lookup_transform(a.frame, 'base_footprint', rclpy.time.Time())
        ox, oy = tf.transform.translation.x, tf.transform.translation.y; q = tf.transform.rotation
        yaw = 2 * math.atan2(q.z, q.w)
        path = Path(); path.header.frame_id = a.frame
        for k in range(31):
            p = PoseStamped(); p.header.frame_id = a.frame
            p.pose.position.x = ox + 0.01 * k * math.cos(yaw); p.pose.position.y = oy + 0.01 * k * math.sin(yaw)
            p.pose.orientation = q; path.poses.append(p)
        track('NORMAL 0.30 m (앞 직선, 끝 0.10 m APPROACH, precise_end)', mode=TrackGoal.NORMAL, path=path,
              approach_distance=0.10, precise_end=True)
except KeyboardInterrupt:
    print('Ctrl+C: STOP')
finally:
    stop_all(); n.destroy_node(); rclpy.shutdown()

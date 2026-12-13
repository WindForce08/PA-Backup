#!/usr/bin/env python3
"""체크리스트 2번: 주행 중 STOP · 새 목표로 바꾸기 · /estop (주행·팔) · REVERSE — 2026-12-10.
바퀴가 떠 있는 상태 전제. control_master 는 behavior_test 와 같은 시험용 값으로 떠 있어야 한다.

  PI_IP=<주소> source ~/GIT/LogiCat/real_2026-12-10/env.bash
  python3 ~/GIT/LogiCat/real_2026-12-10/stop_test.py            # A–E 전부
  python3 ~/GIT/LogiCat/real_2026-12-10/stop_test.py --only C E # 일부만
  --frame map|odom: REVERSE 경로 좌표계 (기본 map = 미로 control 기본값, 박스 시험 덮어쓰기는 odom)

A STRAIGHT +0.30 중 1.5 s 뒤 TrackGoal STOP      → 앞 목표 CANCELED, STOP 목표 SUCCEEDED, 바퀴 멈춤
B STRAIGHT +0.30 중 1.0 s 뒤 SPIN +45° 로 바꿈    → 앞 목표 CANCELED, 새 목표 SUCCEEDED (끝나고 SPIN -45°로 되돌림)
C SPIN +90° 중 1.0 s 뒤 /estop                    → CANCELED 'estop', 바퀴 멈춤
D 팔 drive → carry 중 0.7 s 뒤 /estop             → 팔 CANCELED, 관절이 그 자리에 멈춤 (끝나면 POSE drive)
E REVERSE 0.20 m (odom 경로, 앞을 본 채 뒤로)      → SUCCEEDED, 뒤로 0.20 m
'멈춤' = /odom 속도 |v| < 0.005 m/s, |w| < 0.02 rad/s 가 된 시각 (멈춤 명령 뒤 몇 초인지, 그동안 간 거리)
"""
import argparse, math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from logicat_interfaces.msg import ArmGoal, ArmStatus, TrackGoal, TrackStatus

ap = argparse.ArgumentParser()
ap.add_argument('--only', nargs='*', default=list('ABCDE'))
ap.add_argument('--frame', choices=['map', 'odom'], default='map', help='REVERSE 경로 좌표계 = control frames.map')
a = ap.parse_args()

rclpy.init(); n = Node('stop_test')
from tf2_ros import Buffer, TransformListener
tfbuf = Buffer(); tfl = TransformListener(tfbuf, n)
status_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        history=HistoryPolicy.KEEP_LAST)
rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
arm_pub = n.create_publisher(ArmGoal, '/arm/goal', rel)
trk_pub = n.create_publisher(TrackGoal, '/track/goal', rel)
estop_pub = n.create_publisher(Empty, '/estop', rel)
st = {'arm': {}, 'trk': {}, 'js': None, 'odom': None, 'cmd_t': 0.0}
n.create_subscription(ArmStatus, '/arm/status', lambda m: st['arm'].__setitem__(m.id, m), status_qos)
n.create_subscription(TrackStatus, '/track/status', lambda m: st['trk'].__setitem__(m.id, m), status_qos)
n.create_subscription(JointState, '/joint_states', lambda m: st.__setitem__('js', m), 10)
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('odom', m), 10)


def on_cmd(m):
    if abs(m.twist.linear.x) > 1e-4 or abs(m.twist.angular.z) > 1e-4:
        st['cmd_t'] = time.time()


n.create_subscription(TwistStamped, '/cmd_vel', on_cmd, 10)
NAMES = {0: 'RUNNING', 1: 'SUCCEEDED', 2: 'FAILED', 3: 'CANCELED'}
gid = int(time.time()) % 100000 * 10 + 5
res = {}


def spin(sec):
    t = time.time()
    while time.time() - t < sec:
        rclpy.spin_once(n, timeout_sec=0.01)


def pose():
    o = st['odom'].pose.pose; q = o.orientation
    return o.position.x, o.position.y, 2 * math.atan2(q.z, q.w)


def speed():
    t = st['odom'].twist.twist
    return abs(t.linear.x), abs(t.angular.z)


def jv():
    d = dict(zip(st['js'].name, st['js'].position))
    return [d.get(j, float('nan')) for j in ('joint1', 'joint2', 'joint3', 'joint4')]


def fmt_j(v):
    return '[' + ', '.join(f'{x:+.3f}' for x in v) + ']'


def end(kind, i, timeout=30.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        rclpy.spin_once(n, timeout_sec=0.01)
        m = st[kind].get(i)
        if m is not None and m.state != 0:
            return m
    return None


def show(tag, kind, i):
    m = end(kind, i)
    if m is None:
        print(f'   {tag} id {i}: 끝 상태 없음 (시간 초과)'); return None
    extra = f" detail '{m.detail}'" if kind == 'trk' else f" phase '{m.phase}'"
    print(f'   {tag} id {i}: {NAMES.get(m.state, m.state)}{extra}')
    return m


def until_still(t_cmd, x0, y0, yaw0, timeout=3.0):
    while time.time() - t_cmd < timeout:
        spin(0.02)
        v, w = speed()
        if v < 0.005 and w < 0.02:
            break
    dt = time.time() - t_cmd
    x, y, yaw = pose()
    d = math.hypot(x - x0, y - y0); dyaw = math.degrees(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
    last = st['cmd_t'] - t_cmd
    print(f'   멈춤까지 {dt:.2f} s, 그동안 {d*1000:.1f} mm / {dyaw:+.1f}°, 마지막 0 아닌 /cmd_vel 은 명령 {last:+.2f} s 뒤')
    return dt, d, dyaw


def track(**kw):
    global gid
    gid += 1
    g = TrackGoal(); g.id = gid
    for k, v in kw.items():
        setattr(g, k, v)
    trk_pub.publish(g)
    return gid


def arm(**kw):
    global gid
    gid += 1
    g = ArmGoal(); g.id = gid; g.joint1 = float('nan')
    for k, v in kw.items():
        setattr(g, k, v)
    arm_pub.publish(g)
    return gid


print('control_master 기다리는 중', flush=True)
t0 = time.time()
while (arm_pub.get_subscription_count() == 0 or estop_pub.get_subscription_count() == 0
       or st['js'] is None or st['odom'] is None):
    spin(0.2)
    if time.time() - t0 > 15:
        sys.exit('control_master·/joint_states·/odom 중 없는 것이 있음')
print(f'시작 관절 {fmt_j(jv())}  odom x {pose()[0]:+.3f} y {pose()[1]:+.3f} yaw {math.degrees(pose()[2]):+.1f}°')

try:
    if 'A' in a.only:
        print('\n== A STRAIGHT +0.30 m 중 1.5 s 뒤 STOP', flush=True)
        i = track(mode=TrackGoal.STRAIGHT, distance=0.30); spin(1.5)
        v, w = speed(); x0, y0, yaw0 = pose(); t = time.time()
        j = track(mode=TrackGoal.STOP)
        print(f'   STOP 보낼 때 속도 {v:.3f} m/s')
        m1 = show('STRAIGHT', 'trk', i); m2 = show('STOP', 'trk', j)
        r = until_still(t, x0, y0, yaw0)
        res['A'] = bool(m1 and m1.state == 3 and m2 and m2.state == 1 and r[0] < 1.0)
        spin(1.0)

    if 'B' in a.only:
        print('\n== B STRAIGHT +0.30 m 중 1.0 s 뒤 SPIN +45° 로 바꿈', flush=True)
        i = track(mode=TrackGoal.STRAIGHT, distance=0.30); spin(1.0)
        yaw0 = pose()[2]
        j = track(mode=TrackGoal.SPIN, angle=math.pi / 4)
        m1 = show('STRAIGHT', 'trk', i); m2 = show('SPIN +45°', 'trk', j)
        spin(0.5); dyaw = math.degrees(math.atan2(math.sin(pose()[2] - yaw0), math.cos(pose()[2] - yaw0)))
        print(f'   바꾼 뒤 회전 {dyaw:+.1f}° (목표 +45°)')
        res['B'] = bool(m1 and m1.state == 3 and m2 and m2.state == 1)
        k = track(mode=TrackGoal.SPIN, angle=-math.pi / 4); show('되돌림 SPIN -45°', 'trk', k); spin(1.0)

    if 'C' in a.only:
        print('\n== C SPIN +90° 중 1.0 s 뒤 /estop', flush=True)
        i = track(mode=TrackGoal.SPIN, angle=math.pi / 2); spin(1.0)
        v, w = speed(); x0, y0, yaw0 = pose(); t = time.time()
        estop_pub.publish(Empty())
        print(f'   /estop 보낼 때 각속도 {w:.3f} rad/s')
        m1 = show('SPIN', 'trk', i)
        r = until_still(t, x0, y0, yaw0)
        res['C'] = bool(m1 and m1.state == 3 and 'estop' in m1.detail and r[0] < 1.0)
        spin(1.0)

    if 'D' in a.only:
        print('\n== D 팔 drive → carry 중 0.7 s 뒤 /estop', flush=True)
        i0 = arm(mode=ArmGoal.POSE, pose_name='drive'); show('준비 POSE drive', 'arm', i0); spin(0.5)
        j_start = jv()
        i = arm(mode=ArmGoal.POSE, pose_name='carry'); spin(0.7)
        j_at = jv(); estop_pub.publish(Empty())
        m1 = show('POSE carry', 'arm', i)
        spin(1.5); j_after = jv()
        drift = max(abs(p - q) for p, q in zip(j_after, j_at))
        moved = max(abs(p - q) for p, q in zip(j_at, j_start))
        print(f'   시작 {fmt_j(j_start)}\n   estop 때 {fmt_j(j_at)} (그때까지 최대 {math.degrees(moved):.1f}°)'
              f'\n   1.5 s 뒤 {fmt_j(j_after)} (estop 뒤 더 간 것 최대 {math.degrees(drift):.1f}°)')
        res['D'] = bool(m1 and m1.state == 3 and moved > 0.05 and drift < math.radians(5))
        k = arm(mode=ArmGoal.POSE, pose_name='drive'); show('되돌림 POSE drive', 'arm', k)

    if 'E' in a.only:
        print('\n== E REVERSE 0.20 m (앞을 본 채 뒤로)', flush=True)
        x0, y0, yaw0 = pose()   # 결과 비교는 odom (바퀴)
        tf = tfbuf.lookup_transform(a.frame, 'base_footprint', rclpy.time.Time())
        fx, fy = tf.transform.translation.x, tf.transform.translation.y; q = tf.transform.rotation
        fyaw = 2 * math.atan2(q.z, q.w)
        path = Path(); path.header.frame_id = a.frame
        for k in range(21):
            p = PoseStamped(); p.header.frame_id = a.frame
            p.pose.position.x = fx - 0.01 * k * math.cos(fyaw); p.pose.position.y = fy - 0.01 * k * math.sin(fyaw)
            p.pose.orientation = q; path.poses.append(p)
        t = time.time(); i = track(mode=TrackGoal.REVERSE, path=path)
        m1 = show('REVERSE', 'trk', i); spin(0.5)
        x, y, yaw = pose()
        along = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
        side = -(x - x0) * math.sin(yaw0) + (y - y0) * math.cos(yaw0)
        dyaw = math.degrees(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
        print(f'   {time.time()-t:.1f} s, 앞뒤 {along*1000:+.0f} mm (목표 -200), 옆 {side*1000:+.0f} mm, 방향 {dyaw:+.1f}°')
        res['E'] = bool(m1 and m1.state == 1 and abs(along + 0.20) < 0.03)
except KeyboardInterrupt:
    print('Ctrl+C')
finally:
    track(mode=TrackGoal.STOP); arm(mode=ArmGoal.STOP); spin(0.5)
    print('\n결과: ' + '  '.join(f"{k} {'통과' if v else '확인 필요'}" for k, v in res.items()))
    n.destroy_node(); rclpy.shutdown()

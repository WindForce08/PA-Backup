#!/usr/bin/env python3
"""미로 설정 control_master 의 명령 경로 확인 (박스 위, 바퀴 뜸) — 2026-12-10.
control_master(기본 설정: map 좌표, /cmd_vel_smoothed) → collision_monitor(Pi) → /cmd_vel → diff_drive.
박스 위라 IMU 회전·AMCL 이 실제 움직임을 못 보므로 끝 판정은 의미 없음: 동작마다 guard 초 뒤 STOP 으로 끊는다.

  python3 chain_test.py
보는 것: 동작마다 /cmd_vel_smoothed 와 /cmd_vel 의 개수·평균 속도, 처음 0 아닌 명령이 나온 시각 차이(collision_monitor 지연),
         /collision_monitor_state 의 action_type, /odom 바퀴 속도, TrackStatus 끝 상태
"""
import math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import TwistStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from logicat_interfaces.msg import TrackGoal, TrackStatus
from tf2_ros import Buffer, TransformListener
try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:
    CollisionMonitorState = None

rclpy.init(); n = Node('chain_test')
sq = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST)
pub = n.create_publisher(TrackGoal, '/track/goal', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
buf = Buffer(); TransformListener(buf, n)
st = {'trk': {}, 'sm': [], 'cv': [], 'od': [], 'cm': []}
n.create_subscription(TrackStatus, '/track/status', lambda m: st['trk'].__setitem__(m.id, m), sq)
n.create_subscription(TwistStamped, '/cmd_vel_smoothed', lambda m: st['sm'].append((time.time(), m.twist.linear.x, m.twist.angular.z)), 50)
n.create_subscription(TwistStamped, '/cmd_vel', lambda m: st['cv'].append((time.time(), m.twist.linear.x, m.twist.angular.z)), 50)
n.create_subscription(Odometry, '/odom', lambda m: st['od'].append((time.time(), m.twist.twist.linear.x, m.twist.twist.angular.z)), 50)
if CollisionMonitorState:
    n.create_subscription(CollisionMonitorState, '/collision_monitor_state',
                          lambda m: st['cm'].append((time.time(), m.action_type, m.polygon_name)), 10)
NAMES = {0: 'RUNNING', 1: 'SUCCEEDED', 2: 'FAILED', 3: 'CANCELED'}
CM = {0: '없음', 1: 'STOP', 2: 'SLOWDOWN', 3: 'APPROACH', 4: 'LIMIT'}
gid = int(time.time()) % 100000 * 10 + 1


def spin(sec):
    t = time.time()
    while time.time() - t < sec:
        rclpy.spin_once(n, timeout_sec=0.01)


def summary(t0, t1):
    def part(k):
        v = [x for x in st[k] if t0 <= x[0] <= t1]
        nz = [x for x in v if abs(x[1]) > 1e-4 or abs(x[2]) > 1e-4]
        if not nz:
            return len(v), None, 0.0, 0.0
        return len(v), nz[0][0], sum(x[1] for x in nz) / len(nz), sum(x[2] for x in nz) / len(nz)
    ns, fs, vs, ws = part('sm'); nc, fc, vc, wc = part('cv'); no, fo, vo, wo = part('od')
    print(f'   /cmd_vel_smoothed {ns}개, 움직임 평균 v {vs:+.3f} w {ws:+.3f}')
    print(f'   /cmd_vel          {nc}개, 움직임 평균 v {vc:+.3f} w {wc:+.3f}'
          + (f'  (smoothed 보다 {fc-fs:+.2f} s)' if fs and fc else '  ← 움직임 명령 안 나옴' if fs else ''))
    print(f'   /odom 바퀴        움직임 평균 v {vo:+.3f} w {wo:+.3f}')
    cm = sorted({(a, p) for t, a, p in st['cm'] if t0 <= t <= t1})
    print(f'   collision_monitor: {", ".join(f"{CM.get(a, a)} {p}" for a, p in cm) or "상태 메시지 없음"}')
    return fs, fc


def run(label, guard, **kw):
    global gid
    gid += 1
    g = TrackGoal(); g.id = gid
    for k, v in kw.items():
        setattr(g, k, v)
    print(f'== {label} (id {gid}, {guard:.0f} s 뒤 STOP)', flush=True)
    t0 = time.time(); pub.publish(g)
    m = None
    while time.time() - t0 < guard:
        rclpy.spin_once(n, timeout_sec=0.01)
        m = st['trk'].get(gid)
        if m is not None and m.state != 0:
            break
    ended = m is not None and m.state != 0
    if not ended:
        gid += 1; pub.publish(TrackGoal(id=gid, mode=TrackGoal.STOP))
    spin(1.5)
    m = st['trk'].get(gid if not ended else gid)
    m0 = st['trk'].get(gid - (0 if ended else 1))
    print(f'   결과: {NAMES.get(m0.state, m0.state) if m0 else "상태 없음"}'
          + (f" '{m0.detail}'" if m0 and m0.detail else '') + ('' if ended else ' (STOP 으로 끊음)')
          + (f", 남은 {m0.remaining:.3f}" if m0 else ''))
    return summary(t0, time.time())


t0 = time.time()
while pub.get_subscription_count() == 0 or not st['od']:
    spin(0.2)
    if time.time() - t0 > 15:
        sys.exit('control_master 나 /odom 없음')
spin(3.0)
tf = None
for _ in range(10):
    try:
        tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time()); break
    except Exception:  # noqa: BLE001
        spin(0.5)
try:
    tf = tf or buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
    q = tf.transform.rotation; yaw = 2 * math.atan2(q.z, q.w)
    x0, y0 = tf.transform.translation.x, tf.transform.translation.y
    print(f'map 위치 x {x0:+.3f} y {y0:+.3f} yaw {math.degrees(yaw):+.1f}°')
except Exception as e:  # noqa: BLE001
    sys.exit(f'map -> base_footprint 없음: {e}')
st['cm'].clear()
ONLY_NORMAL = '--normal' in sys.argv
if not ONLY_NORMAL:
  run('STRAIGHT +0.10 m', 4.0, mode=TrackGoal.STRAIGHT, distance=0.10)
  run('SPIN +30°', 3.0, mode=TrackGoal.SPIN, angle=math.radians(30))
tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
q = tf.transform.rotation; yaw = 2 * math.atan2(q.z, q.w); x0, y0 = tf.transform.translation.x, tf.transform.translation.y
print(f'경로 만들 때 map 위치 x {x0:+.3f} y {y0:+.3f} yaw {math.degrees(yaw):+.1f}°')
path = Path(); path.header.frame_id = 'map'
for k in range(31):
    p = PoseStamped(); p.header.frame_id = 'map'
    p.pose.position.x = x0 + 0.01 * k * math.cos(yaw); p.pose.position.y = y0 + 0.01 * k * math.sin(yaw)
    p.pose.orientation = q; path.poses.append(p)
run('NORMAL 0.30 m (map 경로, 0.20 m/s)', 4.0, mode=TrackGoal.NORMAL, path=path)
tf = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
print(f'끝 map 위치 x {tf.transform.translation.x:+.3f} y {tf.transform.translation.y:+.3f} yaw {math.degrees(2*math.atan2(tf.transform.rotation.z, tf.transform.rotation.w)):+.1f}°')
gid += 1; pub.publish(TrackGoal(id=gid, mode=TrackGoal.STOP)); spin(0.5)
n.destroy_node(); rclpy.shutdown()

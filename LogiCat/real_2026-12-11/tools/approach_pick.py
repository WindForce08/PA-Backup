# 미로·지도 없이: 바닥 물체 찾기 -> 바퀴로 접근 (odom, 저속) -> 다시 보기 -> ArmGoal PICK (control_master -> VLA)
# -> ArmGoal PLACE floor -> observe. scratch 도구 (저장소 안 건드림).
# 바퀴는 /cmd_vel 직접 (충돌 모니터 없음): 0.05 m/s, 0.3 rad/s, 라이다 앞 띠 검사, /estop 받으면 멈춤.
import argparse, math, os, threading, time
import numpy as np
import rclpy
import tf2_ros
import tf2_geometry_msgs  # noqa: F401
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, JointState, LaserScan
from std_msgs.msg import Empty
from logicat_interfaces.action import Detect
from logicat_interfaces.msg import ArmGoal, ArmStatus

ap = argparse.ArgumentParser()
ap.add_argument('--cls', default='', help='can / bottle / carton (default: nearest of any)')
ap.add_argument('--stand_x', type=float, default=0.26, help='object this far ahead of base_link when picking')
ap.add_argument('--stand_y', type=float, default=0.035, help='object this far to the left (jaw occlusion)')
ap.add_argument('--place', type=float, nargs=2, default=[0.20, 0.15], help='floor release x y in base_link')
ap.add_argument('--no_place', action='store_true')
ap.add_argument('--v', type=float, default=0.05)
ap.add_argument('--w', type=float, default=0.30)
ap.add_argument('--search_steps', type=int, default=11, help='30 deg turns while nothing is seen')
ap.add_argument('--stand_tol', type=float, default=0.03, help='no PICK if the stand is off by more than this [m]')
ap.add_argument('--force', action='store_true', help='PICK even if the stand is off by more than --stand_tol')
ap.add_argument('--out', required=True)
a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)

FRONT_X, HALF_Y, GUARD = 0.125, 0.16, 0.06   # body front (base_footprint), half width, stop band
rclpy.init(); n = Node('approach_pick')
st = {'phase': 'start', 'last': 0.0, 'grip': float('nan'), 'arm': {}, 'odom': None, 'scan': None, 'estop': False}
rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
def log(s): print(f"{time.strftime('%H:%M:%S')} {s}", flush=True)
def on_img(m):
    t = time.monotonic()
    if t - st['last'] < 0.25: return
    st['last'] = t
    open(f"{a.out}/{time.strftime('%H%M%S')}_{int(t*1000)%1000:03d}_{st['phase']}_g{st['grip']*1000:+.1f}.jpg", 'wb').write(bytes(m.data))
def on_js(m):
    if 'gripper_left_joint' in m.name: st['grip'] = m.position[m.name.index('gripper_left_joint')]
def on_arm(m):
    prev = st['arm'].get(m.id); st['arm'][m.id] = m
    if prev is None or prev.phase != m.phase or prev.state != m.state:
        st['phase'] = m.phase or st['phase']
        log(f"  arm #{m.id} state {m.state} phase {m.phase!r} holding {m.holding} gripper {m.gripper_position:+.4f}"
            + (f" fault {m.fault.code} {m.fault.detail}" if m.fault.code else ''))
def on_odom(m):
    q = m.pose.pose.orientation
    st['odom'] = (m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2)))
def on_estop(_):
    st['estop'] = True
n.create_subscription(CompressedImage, '/camera/relay/color/image_raw/compressed', on_img, qos_profile_sensor_data)
n.create_subscription(JointState, '/joint_states', on_js, 10)
n.create_subscription(ArmStatus, '/arm/status', on_arm, rel)
n.create_subscription(Odometry, '/odom', on_odom, 10)
n.create_subscription(LaserScan, '/scan', lambda m: st.__setitem__('scan', m), qos_profile_sensor_data)
n.create_subscription(Empty, '/estop', on_estop, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
pub_arm = n.create_publisher(ArmGoal, '/arm/goal', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
pub_cmd = n.create_publisher(TwistStamped, '/cmd_vel', 10)
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
ex = MultiThreadedExecutor(); ex.add_node(n); threading.Thread(target=ex.spin, daemon=True).start()
dc = ActionClient(n, Detect, '/detect')

def cmd(v, w):
    m = TwistStamped(); m.header.stamp = n.get_clock().now().to_msg(); m.header.frame_id = 'base_footprint'
    m.twist.linear.x, m.twist.angular.z = float(v), float(w); pub_cmd.publish(m)

def stop():
    for _ in range(5): cmd(0, 0); time.sleep(0.05)

def front_blocked():
    sc = st['scan']
    if sc is None: return False
    try:
        t = buf.lookup_transform('base_footprint', sc.header.frame_id, rclpy.time.Time())
    except Exception:
        return False
    tx, ty = t.transform.translation.x, t.transform.translation.y
    q = t.transform.rotation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
    ang = sc.angle_min + np.arange(len(sc.ranges)) * sc.angle_increment; r = np.array(sc.ranges)
    ok = np.isfinite(r) & (r > sc.range_min)
    x = tx + r[ok]*np.cos(ang[ok]+yaw); y = ty + r[ok]*np.sin(ang[ok]+yaw)
    band = (x > FRONT_X + 0.02) & (x < FRONT_X + GUARD) & (np.abs(y) < HALF_Y + 0.02)
    return int(band.sum()) >= 3

def wrap(a_): return (a_ + math.pi) % (2*math.pi) - math.pi

def turn(angle):
    """In place by angle [rad] on /odom yaw."""
    while st['odom'] is None: time.sleep(0.05)
    y0 = st['odom'][2]; t0 = time.time()
    while True:
        if st['estop']: stop(); raise SystemExit('estop')
        done = wrap(st['odom'][2] - y0)
        left = angle - done
        if abs(left) < math.radians(1.5) or time.time() - t0 > abs(angle) / a.w * 3 + 3: break
        cmd(0, math.copysign(min(a.w, max(0.12, abs(left) * 1.5)), left)); time.sleep(0.05)
    stop(); time.sleep(0.4)
    return wrap(st['odom'][2] - y0)

def forward(dist):
    """Straight by dist [m] (>0 ahead) on /odom, LiDAR front band guard."""
    while st['odom'] is None: time.sleep(0.05)
    x0, y0, _ = st['odom']; t0 = time.time()
    while True:
        if st['estop']: stop(); raise SystemExit('estop')
        d = math.hypot(st['odom'][0] - x0, st['odom'][1] - y0)
        if dist - d < 0.004 or time.time() - t0 > abs(dist) / a.v * 3 + 3: break
        if dist > 0 and front_blocked():
            stop(); log('  forward: LiDAR band ahead -> stop'); break
        cmd(math.copysign(min(a.v, max(0.02, (dist - d) * 1.5)), dist), 0); time.sleep(0.05)
    stop(); time.sleep(0.4)
    return math.hypot(st['odom'][0] - x0, st['odom'][1] - y0)

def to_base(p, frame):
    ps = PointStamped(); ps.header.frame_id = frame; ps.point = p
    t = buf.lookup_transform('base_link', frame, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=2))
    return tf2_geometry_msgs.do_transform_point(ps, t).point

def detect(want=None, cls=''):
    """Nearest whole object (partial = touching the image edge, 12-12: an edge-cut router read as can) of class
    cls or --cls; with want (x, y in base_link): nearest to want, none farther than 0.20 m."""
    st['phase'] = 'detect'
    assert dc.wait_for_server(timeout_sec=10), '/detect not available'
    f = dc.send_goal_async(Detect.Goal(detect_bins=False, frames=5))
    while not f.done(): time.sleep(0.05)
    r = f.result().get_result_async()
    while not r.done(): time.sleep(0.05)
    res = r.result().result; frame = res.header.frame_id; c = []
    for d in res.detections:
        b = to_base(d.position, frame); body = b.x < 0.08
        log(f"  det {d.object_class:7s} {d.confidence:.2f} posture {d.posture} partial {d.partial} "
            f"base ({b.x:+.3f}, {b.y:+.3f}) h {d.height:.3f}{' body' if body else ''}")
        if body or d.object_class not in ('can', 'bottle', 'carton'): continue
        if (cls or a.cls) and d.object_class != (cls or a.cls): continue
        if want is not None and math.hypot(b.x - want[0], b.y - want[1]) > 0.20: continue
        c.append((math.hypot(b.x, b.y), d, b, frame))
    if not c: return None
    ref = want or (0.0, 0.0)
    return min(c, key=lambda k: (bool(k[1].partial), math.hypot(k[2].x - ref[0], k[2].y - ref[1])))

def arm(goal, timeout):
    pub_arm.publish(goal); t0 = time.time()
    while time.time() - t0 < timeout:
        m = st['arm'].get(goal.id)
        if m is not None and m.state != ArmStatus.RUNNING: return m
        time.sleep(0.05)
    return None

NAMES = ['RUNNING', 'SUCCEEDED', 'FAILED', 'CANCELED']
gid = int(time.time()) % 100000 * 10
time.sleep(1.5)
m = arm(ArmGoal(id=gid, mode=ArmGoal.POSE, pose_name='observe', joint1=float('nan')), 30)
log(f"observe pose: {NAMES[m.state] if m else 'timeout'}")
# the detector's jaw mask is for the closed jaw (12-12: an open jaw at start)
m = arm(ArmGoal(id=gid + 4, mode=ArmGoal.GRIP, grip_open=False, joint1=float('nan')), 15)
time.sleep(0.5)
log(f"gripper close: {NAMES[m.state] if m else 'timeout'}, gripper {st['grip']:+.4f}")
if not st['grip'] < -0.0085:
    log('result: gripper not closed (> -0.0085): something in the jaw?'); os._exit(5)

# 1) find: turn 30 deg at a time until something is seen
hit = detect()
for k in range(a.search_steps):
    if hit: break
    log(f"search: nothing, turn 30 deg ({k+1}/{a.search_steps})"); turn(math.radians(30)); hit = detect()
if not hit:
    log('result: nothing found'); os._exit(1)

# 2) approach in up to 3 rounds: turn so the object ends stand_y to the left, then straight to stand_x
for rnd in range(3):
    _, d, b, frame = hit
    dist = math.hypot(b.x, b.y)
    log(f"round {rnd+1}: {d.object_class} at base ({b.x:+.3f}, {b.y:+.3f}), {dist:.3f} m")
    ex_, ey_ = b.x - a.stand_x, b.y - a.stand_y
    if abs(ex_) < 0.02 and abs(ey_) < 0.015:
        break
    st['phase'] = 'approach'
    # bearing that puts the object at +stand_y after a straight run
    head = math.atan2(b.y, b.x) - math.asin(max(-1.0, min(1.0, a.stand_y / max(dist, 1e-3))))
    th = mv = 0.0
    if abs(head) > math.radians(2):
        th = turn(head); log(f"  turn {math.degrees(head):+.1f} deg -> {math.degrees(th):+.1f}")
    run = math.sqrt(max(dist**2 - a.stand_y**2, 0.0)) - a.stand_x
    if abs(run) > 0.01:
        mv = math.copysign(forward(run), run); log(f"  forward {run:+.3f} m -> {mv:+.3f}")
    time.sleep(0.5)
    # where the object should be now, from the turn and run actually made
    want = (b.x * math.cos(th) + b.y * math.sin(th) - mv, -b.x * math.sin(th) + b.y * math.cos(th))
    hit2 = detect(want=want, cls=d.object_class)
    if not hit2:
        log('  lost the object after moving'); os._exit(2)
    hit = hit2
_, d, b, frame = hit
ex_, ey_ = b.x - a.stand_x, b.y - a.stand_y
log(f"stand: {d.object_class} at base ({b.x:+.3f}, {b.y:+.3f}) partial {d.partial}, off ({ex_:+.3f}, {ey_:+.3f})")
if max(abs(ex_), abs(ey_)) > a.stand_tol and not a.force:
    log(f'result: stand off by more than {a.stand_tol} m, no PICK (--force to pick anyway)'); os._exit(4)

# 3) PICK via control_master (VLA)
g = ArmGoal(id=gid + 1, mode=ArmGoal.PICK, object_class=d.object_class, posture=d.posture, yaw=float(d.yaw),
            object_height=float(d.height), joint1=float('nan'))
g.target.header.frame_id = frame; g.target.point = d.position
t0 = time.time(); m = arm(g, 150)
log(f"PICK: {NAMES[m.state] if m else 'timeout'} in {time.time()-t0:.1f} s, gripper {st['grip']:+.4f}")
if m is None or m.state != ArmStatus.SUCCEEDED: os._exit(3)

# 4) PLACE on the floor
if not a.no_place:
    time.sleep(1.0)
    g = ArmGoal(id=gid + 2, mode=ArmGoal.PLACE, bin_class='floor', joint1=float('nan'))
    g.target.header.frame_id = 'base_link'; g.target.point.x, g.target.point.y = a.place
    t0 = time.time(); m = arm(g, 60)
    log(f"PLACE: {NAMES[m.state] if m else 'timeout'} in {time.time()-t0:.1f} s, gripper {st['grip']:+.4f}")
m = arm(ArmGoal(id=gid + 3, mode=ArmGoal.POSE, pose_name='observe', joint1=float('nan')), 30)
log(f"observe pose: {NAMES[m.state] if m else 'timeout'}")
time.sleep(0.5); os._exit(0)

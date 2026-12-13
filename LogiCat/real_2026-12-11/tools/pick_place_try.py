# 구동 없이: /detect -> ArmGoal PICK (control_master -> /execute_pick VLA) -> ArmGoal PLACE floor (IK) -> POSE observe
# scratch 도구, 저장소 안 건드림. 바퀴 명령 없음 (TrackGoal 안 보냄).
import argparse, math, os, threading, time
import rclpy
import tf2_ros
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import CompressedImage, JointState
from logicat_interfaces.action import Detect
from logicat_interfaces.msg import ArmGoal, ArmStatus

ap = argparse.ArgumentParser()
ap.add_argument('--cls', default='', help='can / bottle / carton (default: any)')
ap.add_argument('--place', type=float, nargs=2, default=[0.20, 0.15], help='floor release x y in base_link [m]')
ap.add_argument('--out', required=True)
a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)

rclpy.init(); n = Node('pick_place_try')
st = {'phase': 'start', 'last': 0.0, 'grip': float('nan'), 'arm': {}}
rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
def on_img(m):
    t = time.monotonic()
    if t - st['last'] < 0.25: return
    st['last'] = t
    open(f"{a.out}/{time.strftime('%H%M%S')}_{int(t*1000)%1000:03d}_{st['phase']}_g{st['grip']*1000:+.1f}.jpg", 'wb').write(bytes(m.data))
def on_js(m):
    if 'gripper_left_joint' in m.name: st['grip'] = m.position[m.name.index('gripper_left_joint')]
def on_arm(m):
    prev = st['arm'].get(m.id)
    st['arm'][m.id] = m
    if prev is None or prev.phase != m.phase or prev.state != m.state:
        st['phase'] = m.phase or st['phase']
        print(f"  arm #{m.id} state {m.state} phase {m.phase!r} holding {m.holding} gripper {m.gripper_position:+.4f}"
              + (f" fault {m.fault.code} {m.fault.detail}" if m.fault.code else ''), flush=True)
n.create_subscription(CompressedImage, '/camera/relay/color/image_raw/compressed', on_img, qos_profile_sensor_data)
n.create_subscription(JointState, '/joint_states', on_js, 10)
n.create_subscription(ArmStatus, '/arm/status', on_arm, rel)
pub = n.create_publisher(ArmGoal, '/arm/goal', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
ex = MultiThreadedExecutor(); ex.add_node(n); threading.Thread(target=ex.spin, daemon=True).start()

def wait_done(gid, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        m = st['arm'].get(gid)
        if m is not None and m.state != ArmStatus.RUNNING:
            return m
        time.sleep(0.05)
    return None

def to_base(p, frame):
    ps = PointStamped(); ps.header.frame_id = frame; ps.point = p
    t = buf.lookup_transform('base_link', frame, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=2))
    import tf2_geometry_msgs  # noqa
    return tf2_geometry_msgs.do_transform_point(ps, t).point

gid = int(time.time()) % 100000 * 10
time.sleep(1.5)

# 1) detect
st['phase'] = 'detect'
dc = ActionClient(n, Detect, '/detect'); assert dc.wait_for_server(timeout_sec=10), '/detect not available'
f = dc.send_goal_async(Detect.Goal(detect_bins=False, frames=5))
while not f.done(): time.sleep(0.05)
r = f.result().get_result_async()
while not r.done(): time.sleep(0.05)
res = r.result().result
frame = res.header.frame_id
cands = []
for d in res.detections:
    b = to_base(d.position, frame)
    note = 'body' if b.x < 0.08 else ''
    print(f"  det {d.object_class:7s} {d.confidence:.2f} posture {d.posture} partial {d.partial} base ({b.x:+.3f}, {b.y:+.3f}) h {d.height:.3f} {note}", flush=True)
    if d.object_class in ('can', 'bottle', 'carton') and not note and (not a.cls or d.object_class == a.cls):
        cands.append((math.hypot(b.x, b.y), d, b))
if not cands:
    print('result: no target'); raise SystemExit(1)
_, d, b = min(cands, key=lambda c: c[0])
print(f"target: {d.object_class} base ({b.x:+.3f}, {b.y:+.3f})", flush=True)

# 2) PICK via control_master (pick_method vla -> /execute_pick)
g = ArmGoal(id=gid + 1, mode=ArmGoal.PICK, object_class=d.object_class, posture=d.posture, yaw=float(d.yaw),
            object_height=float(d.height), joint1=float('nan'))
g.target.header.frame_id = frame; g.target.point = d.position
pub.publish(g); t0 = time.time()
m = wait_done(gid + 1, 150)
print(f"PICK: {'timeout' if m is None else ['RUNNING','SUCCEEDED','FAILED','CANCELED'][m.state]} in {time.time()-t0:.1f} s, "
      f"gripper {st['grip']:+.4f}", flush=True)
if m is None or m.state != ArmStatus.SUCCEEDED:
    raise SystemExit(2)

# 3) PLACE on the floor (IK in control_master)
time.sleep(1.0)
g = ArmGoal(id=gid + 2, mode=ArmGoal.PLACE, bin_class='floor', joint1=float('nan'))
g.target.header.frame_id = 'base_link'; g.target.point.x, g.target.point.y = a.place
pub.publish(g); t0 = time.time()
m = wait_done(gid + 2, 60)
print(f"PLACE: {'timeout' if m is None else ['RUNNING','SUCCEEDED','FAILED','CANCELED'][m.state]} in {time.time()-t0:.1f} s, "
      f"gripper {st['grip']:+.4f}", flush=True)

# 4) back to observe
g = ArmGoal(id=gid + 3, mode=ArmGoal.POSE, pose_name='observe', joint1=float('nan'))
pub.publish(g); m = wait_done(gid + 3, 30)
print(f"POSE observe: {'timeout' if m is None else ['RUNNING','SUCCEEDED','FAILED','CANCELED'][m.state]}", flush=True)
time.sleep(0.5)
os._exit(0)

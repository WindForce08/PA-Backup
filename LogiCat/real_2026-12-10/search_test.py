#!/usr/bin/env python3
"""SEARCH 훑기 시험 (차체 멈춤, 팔만) — 2026-12-10. 미션 search.cpp 와 같은 순서를 control_master·/detect 로 직접 한다.
  1) ArmGoal POSE observe  2) joint1 = 각도마다 POSE observe + joint1, settle 0.5 s, /detect  3) POSE drive
  python3 search_test.py [--bins] [--narrow] [--grip keep|open|close] [--angles -60 -30 0 30 60]
- 검출은 카메라 좌표 → base_link 로 바꿔 출력 (TF 는 Pi robot_state_publisher). 단계마다 사진 logs/search_<시각>_<각도>.jpg
"""
import argparse, math, time
import cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState, CompressedImage
from geometry_msgs.msg import PointStamped
import tf2_ros, tf2_geometry_msgs  # noqa: F401
from logicat_interfaces.msg import ArmGoal, ArmStatus
from logicat_interfaces.action import Detect

ap = argparse.ArgumentParser()
ap.add_argument('--bins', action='store_true'); ap.add_argument('--narrow', action='store_true')
ap.add_argument('--grip', choices=['keep', 'open', 'close'], default='keep')
ap.add_argument('--angles', type=float, nargs='*'); ap.add_argument('--settle', type=float, default=0.5)
a = ap.parse_args()
angles = a.angles if a.angles else ([-15.0, 0.0, 15.0] if a.narrow else [-60.0, -30.0, 0.0, 30.0, 60.0])
OUT = '/home/pa31/GIT/LogiCat/real_2026-12-10/logs'; T = time.strftime('%H%M%S')

rclpy.init(); n = Node('search_test')
sq = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
arm_pub = n.create_publisher(ArmGoal, '/arm/goal', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
st = {'arm': {}, 'js': None, 'img': None}
n.create_subscription(ArmStatus, '/arm/status', lambda m: st['arm'].__setitem__(m.id, m), sq)
n.create_subscription(JointState, '/joint_states', lambda m: st.__setitem__('js', m), 10)
n.create_subscription(CompressedImage, '/camera/color/image_raw/compressed', lambda m: st.__setitem__('img', m), qos_profile_sensor_data)
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
det = ActionClient(n, Detect, '/detect')
gid = int(time.time()) % 100000 * 10 + 5000
NAMES = {0: 'RUNNING', 1: 'SUCCEEDED', 2: 'FAILED', 3: 'CANCELED'}


def spin(s):
    t = time.time()
    while time.time() - t < s:
        rclpy.spin_once(n, timeout_sec=0.02)


def jtxt():
    d = dict(zip(st['js'].name, st['js'].position))
    return f"j1 {math.degrees(d['joint1']):+.1f}° grip {d['gripper_left_joint']:+.4f}"


def arm(label, timeout=30, **kw):
    global gid
    gid += 1; g = ArmGoal(); g.id = gid; g.joint1 = float('nan')
    for k, v in kw.items():
        setattr(g, k, v)
    arm_pub.publish(g); t0 = time.time()
    while time.time() - t0 < timeout:
        rclpy.spin_once(n, timeout_sec=0.02); m = st['arm'].get(gid)
        if m is not None and m.state != 0:
            print(f"  팔 {label}: {NAMES[m.state]} {time.time()-t0:.1f} s  {jtxt()}" + (f" fault {m.fault.code} {m.fault.detail}" if m.fault.code else ''))
            return m.state == 1
    print(f"  팔 {label}: 시간 초과"); return False


def detect(tag):
    g = Detect.Goal(); g.detect_bins = a.bins; g.frames = 0
    t0 = time.time(); f = det.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    h = f.result()
    if h is None or not h.accepted:
        print('  /detect 거절·응답 없음'); return
    r = h.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=60)
    if r.result() is None:
        print(f'  /detect {time.time()-t0:.1f} s 안에 결과 없음 → 취소'); h.cancel_goal_async(); return
    res = r.result().result
    print(f"  /detect {time.time()-t0:.1f} s  바닥 {'있음' if res.floor_valid else '없음'}  fault '{res.fault.code}' {res.fault.detail}  검출 {len(res.detections)}개")
    for d in res.detections:
        p = PointStamped(); p.header = res.header; p.header.stamp = rclpy.time.Time().to_msg(); p.point = d.position
        try:
            b = buf.transform(p, 'base_link', timeout=rclpy.duration.Duration(seconds=1.0)).point
            where = f"base_link x {b.x:+.2f} y {b.y:+.2f} z {b.z:+.2f}"
        except Exception as e:  # noqa: BLE001
            where = f"(TF 실패 {type(e).__name__}) cam {d.position.x:+.2f},{d.position.y:+.2f},{d.position.z:+.2f}"
        extra = f" tag {d.tag_id}" if d.object_class == 'bin_tag' else f" h {d.height:.3f} conf {d.confidence:.2f}"
        print(f"    - {d.object_class}{extra}  {where}{'  partial' if d.partial else ''}")
    if st['img'] is not None:
        cv2.imwrite(f"{OUT}/search_{T}_{tag}.jpg", cv2.imdecode(np.frombuffer(st['img'].data, np.uint8), cv2.IMREAD_COLOR))


t0 = time.time()
while (arm_pub.get_subscription_count() == 0 or st['js'] is None) and time.time() - t0 < 15:
    spin(0.2)
if not det.wait_for_server(timeout_sec=15):
    raise SystemExit('/detect 서버 없음')
print(f"SEARCH 시험: 각도 {angles}, detect_bins {a.bins}, 그리퍼 {a.grip}, 시작 {jtxt()}")
if a.grip != 'keep':
    arm(f'GRIP {a.grip}', mode=ArmGoal.GRIP, grip_open=(a.grip == 'open'))
arm('POSE observe', mode=ArmGoal.POSE, pose_name='observe')
for ang in angles:
    print(f"== joint1 {ang:+.0f}°")
    if arm(f'observe joint1 {ang:+.0f}°', mode=ArmGoal.POSE, pose_name='observe', joint1=math.radians(ang)):
        spin(a.settle); detect(f"{ang:+.0f}")
arm('POSE drive', mode=ArmGoal.POSE, pose_name='drive')
n.destroy_node(); rclpy.shutdown()

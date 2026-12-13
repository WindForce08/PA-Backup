#!/usr/bin/env python3
"""터미널 모니터: 미션·하드웨어 상태 + 라이다·카메라·위치 추정·명령 — 2026-12-10. 읽기만 한다 (아무것도 안 보냄).

  PI_IP=<주소> source ~/GIT/LogiCat/real_2026-12-10/env.bash
  python3 ~/GIT/LogiCat/real_2026-12-10/watch.py            # 1초마다 화면 갱신, 상태가 바뀐 줄은 logs/watch_<시각>.log 에도
  python3 ~/GIT/LogiCat/real_2026-12-10/watch.py --images   # 영상 수신률까지 (영상을 받으므로 Wi-Fi 를 /detect 와 나눠 씀:
                                                            #  미션 중에는 쓰지 않는다)
빨간 글씨(!)가 뜨면 그 줄을 본다: 토픽이 1 s 넘게 안 옴, HW FAULT, 미션 FAULT, collision_monitor 가 막음 등.
"""
import argparse, math, os, sys, time
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from sensor_msgs.msg import LaserScan, CameraInfo, CompressedImage, JointState
from logicat_interfaces.msg import MissionState, HwState, TrackStatus, ArmStatus, MissionEvent
try:
    from nav2_msgs.msg import CollisionMonitorState
except ImportError:
    CollisionMonitorState = None

ap = argparse.ArgumentParser(); ap.add_argument('--images', action='store_true'); a = ap.parse_args()
LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs', time.strftime('watch_%H%M%S.log'))
rclpy.init(); n = Node('watch_monitor')
latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)
latched20 = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST)
rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
T = {}          # topic -> deque of arrival times (rate)
L = {}          # topic -> last message
EV = deque(maxlen=6)


def cb(name):
    def f(m):
        T.setdefault(name, deque(maxlen=200)).append(time.time()); L[name] = m
    return f


def sub(t, name, qos):
    n.create_subscription(t, name, cb(name), qos)


sub(MissionState, '/mission/state', latched); sub(HwState, '/hw/state', latched)
sub(LaserScan, '/scan', qos_profile_sensor_data); sub(CameraInfo, '/camera/color/camera_info', qos_profile_sensor_data)
sub(PoseWithCovarianceStamped, '/amcl_pose', latched)
sub(TrackStatus, '/track/status', latched20); sub(ArmStatus, '/arm/status', latched20)
sub(TwistStamped, '/cmd_vel_smoothed', 10); sub(TwistStamped, '/cmd_vel', 10)
sub(JointState, '/joint_states', 10)
if CollisionMonitorState:
    sub(CollisionMonitorState, '/collision_monitor_state', 10)
if a.images:
    sub(CompressedImage, '/camera/color/image_raw/compressed', rel)
    sub(CompressedImage, '/camera/aligned_depth_to_color/image_raw/compressedDepth', rel)


def on_ev(m):
    line = f"{time.strftime('%H:%M:%S')} {'HW' if m.machine == 0 else 'MS'} {m.from_state}->{m.to_state} {m.reason}"
    EV.append(line)
    with open(LOG, 'a') as f:
        f.write(line + '\n')


n.create_subscription(MissionEvent, '/mission/events', on_ev, rel)
RED, GRN, YEL, DIM, RST = '\033[31m', '\033[32m', '\033[33m', '\033[2m', '\033[0m'
HW = {0: 'IDLE', 1: 'RUN', 2: 'FAULT'}
MS = {0: 'WAIT', 1: 'SEARCH', 2: 'PATH_PLANNING', 3: 'PATH_TRACKING', 4: 'PICK', 5: 'PLACE', 6: 'FAULT', 7: 'DONE'}
ST = {0: 'RUNNING', 1: 'SUCCEEDED', 2: 'FAILED', 3: 'CANCELED'}
CM = {0: '-', 1: 'STOP', 2: 'SLOWDOWN', 3: 'APPROACH', 4: 'LIMIT'}


def rate(name):
    d = T.get(name)
    if not d:
        return None, None
    now = time.time(); age = now - d[-1]
    recent = [t for t in d if now - t <= 3.0]
    return (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 2 else 0.0, age


def topic_line(label, name, want):
    hz, age = rate(name)
    if hz is None:
        return f'{RED}! {label:22s} 안 옴{RST}'
    bad = age > 1.0 or (want and hz < want)
    return f"{RED + '! ' if bad else '  '}{label:22s} {hz:5.1f} Hz  (마지막 {age:4.1f} s 전){RST if bad else ''}"


last_state = None
try:
    while rclpy.ok():
        t_end = time.time() + 1.0
        while time.time() < t_end:
            rclpy.spin_once(n, timeout_sec=0.05)
        out = [f"{DIM}{time.strftime('%H:%M:%S')}  도메인 {os.environ.get('ROS_DOMAIN_ID')}  Pi {os.environ.get('ROS_STATIC_PEERS')}  로그 {LOG}{RST}"]
        hw = L.get('/hw/state'); ms = L.get('/mission/state')
        if hw:
            c = RED if hw.state == 2 else GRN if hw.state == 1 else YEL
            f = ', '.join(f'{x.code} {x.detail}' for x in hw.faults)
            out.append(f"{c}HW  {HW.get(hw.state, hw.state):5s}{RST}  배터리 {hw.battery_voltage:.2f} V"
                       + (f"  {RED}고장 {f}{RST}" if f else '') + (f"  경고 {list(hw.warnings)}" if hw.warnings else ''))
        else:
            out.append(f'{RED}! HW 상태 없음 (mission_node 가 안 떠 있음){RST}')
        if ms:
            c = RED if ms.state == 6 else GRN if ms.state in (1, 2, 3, 4, 5) else YEL
            out.append(f"{c}미션 {ms.state_line}{RST}" + (f"  {RED}{ms.fault.code} {ms.fault.detail}{RST}" if ms.fault.code else ''))
            if (ms.state, ms.fault.code) != last_state:
                last_state = (ms.state, ms.fault.code)
                with open(LOG, 'a') as fh:
                    fh.write(f"{time.strftime('%H:%M:%S')} 미션 {ms.state_line} {ms.fault.code}\n")
        else:
            out.append(f'{YEL}  미션 상태 없음 (real.launch.py 가 안 떠 있으면 정상){RST}')
        out.append('')
        out.append(topic_line('라이다 /scan', '/scan', 5))
        out.append(topic_line('카메라 camera_info', '/camera/color/camera_info', 5))
        if a.images:
            out.append(topic_line('color 압축', '/camera/color/image_raw/compressed', 8))
            out.append(topic_line('깊이 압축', '/camera/aligned_depth_to_color/image_raw/compressedDepth', 8))
        out.append(topic_line('관절 /joint_states', '/joint_states', 10))
        am = L.get('/amcl_pose')
        if am:
            p = am.pose.pose; yaw = math.degrees(2 * math.atan2(p.orientation.z, p.orientation.w))
            cov = am.pose.covariance; sd = math.sqrt(max(cov[0], 0) + max(cov[7], 0))
            age = time.time() - T['/amcl_pose'][-1]
            c = RED if sd > 0.15 else ''
            out.append(f"{c}  AMCL 위치            x {p.position.x:+.2f} y {p.position.y:+.2f} yaw {yaw:+6.1f}°  흩어짐 {sd*100:.0f} cm  ({age:.0f} s 전 갱신){RST if c else ''}")
        else:
            out.append(f'{YEL}  AMCL 위치 없음 (위치 추정 loc 이 안 떠 있음){RST}')
        sm, cv = L.get('/cmd_vel_smoothed'), L.get('/cmd_vel')
        if sm or cv:
            s = f"v {sm.twist.linear.x:+.2f} w {sm.twist.angular.z:+.2f}" if sm else '-'
            c2 = f"v {cv.twist.linear.x:+.2f} w {cv.twist.angular.z:+.2f}" if cv else '-'
            out.append(f'  명령 control→         {s}   collision_monitor→바퀴 {c2}')
        cmst = L.get('/collision_monitor_state')
        if cmst and cmst.action_type:
            out.append(f'{RED}! collision_monitor {CM.get(cmst.action_type, cmst.action_type)} ({cmst.polygon_name}){RST}')
        js = L.get('/joint_states')
        if js and 'gripper_left_joint' in js.name:
            g = js.position[js.name.index('gripper_left_joint')]
            # 미션과 같은 기준: grip.closed -0.010 + empty_margin 0.0015 (12-12 페트병은 -0.0042 로 잡혀 있었다)
            out.append(f"  그리퍼 {g:+.4f} m  ({'잡음' if g > -0.0085 else '빈 것'})")
        tr = L.get('/track/status'); ar = L.get('/arm/status')
        if tr:
            out.append(f"  주행 id {tr.id} {ST.get(tr.state, tr.state)} 남은 {tr.remaining:.2f} {tr.detail}")
        if ar:
            out.append(f"  팔   id {ar.id} {ST.get(ar.state, ar.state)} {ar.phase}" + (f" {RED}{ar.fault.code} {ar.fault.detail}{RST}" if ar.fault.code else ''))
        out.append('')
        out.append('최근 상태 이벤트:')
        out += ['  ' + e for e in EV] or ['  (없음)']
        sys.stdout.write('\033[H\033[2J' + '\n'.join(out) + '\n'); sys.stdout.flush()
except KeyboardInterrupt:
    pass
finally:
    n.destroy_node(); rclpy.shutdown()

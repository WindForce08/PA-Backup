#!/usr/bin/env python3
"""12-10 저녁: 위치 추정 감시. 2초마다 /scan 을 AMCL 자세로 지도에 대 보고 (벽 6 cm 안 비율),
기준(--min, 기본 0.40) 아래가 --count(기본 2)번 이어지면 /hw/stop 을 부른다 (미션만 멈춤, 컨트롤러 유지).
    PI_IP=<주소> source env.bash && python3 loc_guard.py --map <Pi 지도 yaml 사본>
"""
import argparse, math, os, time, yaml, numpy as np, rclpy
from PIL import Image
from scipy.ndimage import distance_transform_edt
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_srvs.srv import Trigger
import tf2_ros

ap = argparse.ArgumentParser()
ap.add_argument('--map', required=True); ap.add_argument('--min', type=float, default=0.40)
ap.add_argument('--count', type=int, default=2); ap.add_argument('--max-turn', type=float, default=0.2); ap.add_argument('--period', type=float, default=2.0)
a = ap.parse_args()
m = yaml.safe_load(open(a.map)); img = np.array(Image.open(os.path.join(os.path.dirname(a.map), m['image'])))
res = m['resolution']; ox, oy = m['origin'][:2]; H, W = img.shape
dist = distance_transform_edt(~(img < 100)) * res

def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

class Guard(Node):
    def __init__(s):
        super().__init__('loc_guard'); s.scan = None; s.amcl = None; s.low = 0; s.laser = None
        s.buf = tf2_ros.Buffer(); s.tl = tf2_ros.TransformListener(s.buf, s)
        s.create_subscription(LaserScan, '/scan', lambda x: setattr(s, 'scan', x), qos_profile_sensor_data)
        s.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda x: setattr(s, 'amcl', x),
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        s.stop = s.create_client(Trigger, '/hw/stop')
        s.wz = 0.0   # 21:1x: turning on the spot smears the scan (27% while turning, 74% right after) -> no check then
        s.create_subscription(Odometry, '/odom', lambda x: setattr(s, 'wz', x.twist.twist.angular.z), qos_profile_sensor_data)
        s.create_timer(a.period, s.check)

    def check(s):
        if s.scan is None or s.amcl is None:
            return
        if abs(s.wz) > a.max_turn:
            return
        sc = s.scan
        try:   # map -> laser at the scan's own time (the latest /amcl_pose lags while the robot turns)
            t = s.buf.lookup_transform('map', sc.header.frame_id, rclpy.time.Time.from_msg(sc.header.stamp),
                                       timeout=rclpy.duration.Duration(seconds=0.3))
        except Exception as e:
            print(f'{time.strftime("%H:%M:%S")} TF map->{sc.header.frame_id} 없음: {str(e)[:80]}', flush=True)
            return
        tx, ty, yaw = t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
        ang = sc.angle_min + np.arange(len(sc.ranges)) * sc.angle_increment; r = np.array(sc.ranges)
        ok = np.isfinite(r) & (r > sc.range_min) & (r < min(sc.range_max, 3.0)); ang, r = ang[ok], r[ok]
        px, py = r * np.cos(ang), r * np.sin(ang)
        c, si = math.cos(yaw), math.sin(yaw)
        mx, my = tx + c * px - si * py, ty + si * px + c * py
        p = s.amcl.pose.pose
        col = ((mx - ox) / res).astype(int); row = H - 1 - ((my - oy) / res).astype(int)
        inside = (col >= 0) & (col < W) & (row >= 0) & (row < H)
        d = np.full(len(mx), 1.0); d[inside] = dist[row[inside], col[inside]]
        f = float((d < 0.06).mean()) if len(d) else 0.0
        s.low = s.low + 1 if f < a.min else 0
        print(f'{time.strftime("%H:%M:%S")} 라이다 ({tx:.2f}, {ty:.2f}, {math.degrees(yaw):.0f}°) '
              f'맞음 {f * 100:.0f}%' + (f'  낮음 {s.low}/{a.count}' if s.low else ''), flush=True)
        if s.low == a.count:
            print(f'{time.strftime("%H:%M:%S")} !! 위치 추정이 지도와 안 맞음 → /hw/stop', flush=True)
            s.stop.call_async(Trigger.Request())

rclpy.init(); rclpy.spin(Guard())

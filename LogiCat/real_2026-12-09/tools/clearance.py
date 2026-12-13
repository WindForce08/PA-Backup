#!/usr/bin/env python3
"""/scan 한 장을 base_link 기준으로 바꿔 로봇 몸 바깥 앞·뒤·좌·우의 가장 가까운 장애물 거리를 출력한다(읽기만).
거리는 로봇 몸 가장자리부터의 여유(m)다. FOOTPRINT 상자: x -0.205..0.125, y -0.16..0.16 (yawcomp robot.env)."""
import math, sys, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import tf2_ros
XMIN, XMAX, YMIN, YMAX = -0.205, 0.125, -0.16, 0.16
rclpy.init(); n = Node('clearance_check'); buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
scan = []
n.create_subscription(LaserScan, '/scan', lambda m: scan.append(m), qos_profile_sensor_data)
t0 = n.get_clock().now()
while rclpy.ok() and (not scan or not buf.can_transform('base_link', scan[-1].header.frame_id, rclpy.time.Time())):
    rclpy.spin_once(n, timeout_sec=0.1)
    if (n.get_clock().now() - t0).nanoseconds > 12e9: print('scan 또는 TF 못 받음'); sys.exit(2)
m = scan[-1]; tr = buf.lookup_transform('base_link', m.header.frame_id, rclpy.time.Time()).transform
q = tr.rotation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); tx, ty = tr.translation.x, tr.translation.y
best = {'앞': 9.9, '뒤': 9.9, '왼쪽': 9.9, '오른쪽': 9.9}; inside = 0
for i, r in enumerate(m.ranges):
    if not (m.range_min < r < min(m.range_max, 3.0)): continue
    a = m.angle_min + i*m.angle_increment + yaw
    x, y = tx + r*math.cos(a), ty + r*math.sin(a)
    if XMIN <= x <= XMAX and YMIN <= y <= YMAX: inside += 1; continue
    if YMIN <= y <= YMAX: k, d = ('앞', x - XMAX) if x > XMAX else ('뒤', XMIN - x)
    elif XMIN <= x <= XMAX: k, d = ('왼쪽', y - YMAX) if y > YMAX else ('오른쪽', YMIN - y)
    else: continue
    best[k] = min(best[k], d)
print('  '.join(f'{k} {v:.2f} m' if v < 9 else f'{k} 3 m 넘게 비었음' for k, v in best.items()), f'(몸 안 점 {inside}개 제외, 라이다 yaw {math.degrees(yaw):+.0f}°)')
mins = [v for v in best.values()]
need = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
if len(sys.argv) > 1 and sys.argv[1] in best:
    ok = best[sys.argv[1]] >= need; print(('통과' if ok else '막힘') + f': {sys.argv[1]} 여유 {best[sys.argv[1]]:.2f} m, 필요 {need:.2f} m'); sys.exit(0 if ok else 1)

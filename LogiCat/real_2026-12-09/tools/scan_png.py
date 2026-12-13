#!/usr/bin/env python3
"""/scan 한 장을 base_link 기준 점 그림(PNG)으로 저장. 로봇 몸 상자와 앞 방향 화살표 포함."""
import math, sys, rclpy, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import tf2_ros
out = sys.argv[1]
rclpy.init(); n = Node('scan_png'); buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n); scans = []
n.create_subscription(LaserScan, '/scan', lambda m: scans.append(m), qos_profile_sensor_data)
t0 = n.get_clock().now()
while not scans or not buf.can_transform('base_link', scans[-1].header.frame_id, rclpy.time.Time()):
    rclpy.spin_once(n, timeout_sec=0.1)
    if (n.get_clock().now() - t0).nanoseconds > 15e9: print('scan/TF 없음'); sys.exit(2)
for _ in range(5): rclpy.spin_once(n, timeout_sec=0.1)
m = scans[-1]; tr = buf.lookup_transform('base_link', m.header.frame_id, rclpy.time.Time()).transform
q = tr.rotation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
xs, ys = [], []
for i, r in enumerate(m.ranges):
    if m.range_min < r < m.range_max:
        a = m.angle_min + i*m.angle_increment + yaw
        xs.append(tr.translation.x + r*math.cos(a)); ys.append(tr.translation.y + r*math.sin(a))
fig, ax = plt.subplots(figsize=(8, 8)); ax.scatter(ys, xs, s=4, c='k')
ax.add_patch(plt.Rectangle((-0.16, -0.205), 0.32, 0.33, fill=False, ec='b')); ax.arrow(0, 0, 0, 0.2, width=0.02, color='r')
ax.set_xlabel('y (+ = 로봇 왼쪽) [m]'); ax.set_ylabel('x (+ = 로봇 앞) [m]'); ax.invert_xaxis(); ax.set_aspect('equal'); ax.grid(True)
lim = 2.5; ax.set_xlim(lim, -lim); ax.set_ylim(-lim, lim)
ax.set_title(f'/scan {len(xs)} pts, frame {m.header.frame_id}, 위=로봇 앞')
fig.savefig(out, dpi=90); print(out, len(xs))

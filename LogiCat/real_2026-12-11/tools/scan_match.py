# 라이다 점이 지도 벽과 겹치는 비율 (AMCL 자세 기준, 읽기만)
import math, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
import tf2_ros
from scipy.ndimage import distance_transform_edt
rclpy.init(); n = Node('scan_match'); S = {}
n.create_subscription(OccupancyGrid, '/map', lambda m: S.__setitem__('map', m),
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
n.create_subscription(LaserScan, '/scan', lambda m: S.__setitem__('scan', m), qos_profile_sensor_data)
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: S.__setitem__('pose', m),
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
import time; t0 = time.time()
while time.time() - t0 < 15 and not all(k in S for k in ('map', 'scan', 'pose')):
    rclpy.spin_once(n, timeout_sec=0.2)
for _ in range(10): rclpy.spin_once(n, timeout_sec=0.1)
m, sc, ps = S['map'], S['scan'], S['pose'].pose.pose
tr = buf.lookup_transform('base_footprint', sc.header.frame_id, rclpy.time.Time()).transform
W, H, r = m.info.width, m.info.height, m.info.resolution; ox, oy = m.info.origin.position.x, m.info.origin.position.y
g = np.array(m.data).reshape(H, W); dist = distance_transform_edt(g < 50) * r
q = ps.orientation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
sq = tr.rotation; syaw = math.atan2(2*(sq.w*sq.z+sq.x*sq.y), 1-2*(sq.y**2+sq.z**2))
a = sc.angle_min + np.arange(len(sc.ranges)) * sc.angle_increment; rg = np.array(sc.ranges)
ok = np.isfinite(rg) & (rg > sc.range_min) & (rg < min(sc.range_max, 3.0)); a, rg = a[ok], rg[ok]
bx = tr.translation.x + rg*np.cos(a+syaw); by = tr.translation.y + rg*np.sin(a+syaw)
mx = ps.position.x + bx*math.cos(yaw) - by*math.sin(yaw); my = ps.position.y + bx*math.sin(yaw) + by*math.cos(yaw)
i = ((mx-ox)/r).astype(int); j = ((my-oy)/r).astype(int); inb = (i >= 0) & (i < W) & (j >= 0) & (j < H)
d = np.full(len(mx), 9.9); d[inb] = dist[j[inb], i[inb]]
print(f'AMCL ({ps.position.x:+.3f}, {ps.position.y:+.3f}, {math.degrees(yaw):+.1f}°)  점 {len(d)}개: 벽 5 cm 안 {np.mean(d<0.05)*100:.0f} %, 10 cm 안 {np.mean(d<0.10)*100:.0f} %, 지도 밖 {np.mean(~inb)*100:.0f} %, 중간값 {np.median(d)*100:.1f} cm')

"""Cartographer pose (TF map->base_footprint) mapped to world with T_world_map from nav_goal's start, vs ground truth."""
import math, sys, time
import rclpy, tf2_ros
from geometry_msgs.msg import PoseStamped
from rclpy.parameter import Parameter
tx, ty, a = map(float, sys.argv[1:4])
rclpy.init(); n = rclpy.create_node('loc', parameter_overrides=[Parameter('use_sim_time', value=True)]); st = {}
n.create_subscription(PoseStamped, '/isaac/ground_truth/pose', lambda m: st.__setitem__('t', m.pose), 10)
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
e = time.monotonic()+3
while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.02)
tr = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
mx, my, mth = tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation)
ex, ey = tx + math.cos(a)*mx - math.sin(a)*my, ty + math.sin(a)*mx + math.cos(a)*my
p = st['t']; d = (yaw(p.orientation) - (mth + a) + math.pi) % (2*math.pi) - math.pi
print(f'SLAM estimate in world ({ex:.3f}, {ey:.3f}), truth ({p.position.x:.3f}, {p.position.y:.3f}): '
      f'{math.hypot(ex-p.position.x, ey-p.position.y)*100:.1f} cm, yaw {math.degrees(d):+.1f} deg')

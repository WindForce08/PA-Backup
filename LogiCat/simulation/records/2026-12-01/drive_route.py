"""Stand-in for a teleop driver: visit world waypoints using /isaac/ground_truth/pose for steering only
(the SLAM stack never sees it). At the end, write the map->world transform from TF map->base_footprint and
the true pose to a JSON file. Usage: drive_route.py out.json x1 y1 x2 y2 ..."""
import json, math, sys, time
import rclpy, tf2_ros
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.parameter import Parameter
out, pts = sys.argv[1], list(map(float, sys.argv[2:]))
wps = list(zip(pts[0::2], pts[1::2]))
rclpy.init(); n = rclpy.create_node('route', parameter_overrides=[Parameter('use_sim_time', value=True)]); st = {}
n.create_subscription(PoseStamped, '/isaac/ground_truth/pose', lambda m: st.__setitem__('t', m.pose), 10)
pub = n.create_publisher(TwistStamped, '/cmd_vel', 10)
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
wrap = lambda a: (a+math.pi) % (2*math.pi) - math.pi
def spin(s):
    e = time.monotonic()+s
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.02)
def send(v, w):
    t = TwistStamped(); t.header.stamp = n.get_clock().now().to_msg(); t.twist.linear.x, t.twist.angular.z = v, w; pub.publish(t)
def pose():
    p = st['t']; return p.position.x, p.position.y, yaw(p.orientation)
spin(2)
for gx, gy in wps:
    while True:  # turn toward the waypoint
        x, y, th = pose(); err = wrap(math.atan2(gy-y, gx-x)-th)
        if abs(err) < 0.03: break
        send(0., max(-0.65, min(0.65, 1.5*err)) if abs(err) > 0.1 else math.copysign(0.15, err)); spin(0.05)
    while True:  # drive with heading correction
        x, y, th = pose(); d = math.hypot(gx-x, gy-y)
        if d < 0.04: break
        err = wrap(math.atan2(gy-y, gx-x)-th)
        send(min(0.12, 0.05+d), max(-0.5, min(0.5, 2.0*err))); spin(0.05)
    for _ in range(5): send(0., 0.); spin(0.05)
    spin(1.0)
    print('reached (%.2f, %.2f)' % pose()[:2], flush=True)
spin(2.0)
tr = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
mx, my = tr.transform.translation.x, tr.transform.translation.y; mth = yaw(tr.transform.rotation)
wx, wy, wth = pose()
a = wth - mth  # T_world_map = T_world_base * inv(T_map_base)
tx = wx - (math.cos(a)*mx - math.sin(a)*my); ty = wy - (math.sin(a)*mx + math.cos(a)*my)
json.dump({'tx': tx, 'ty': ty, 'yaw': a, 'map_pose': [mx, my, mth], 'world_pose': [wx, wy, wth]}, open(out, 'w'))
print('map->world: t=(%.3f, %.3f) yaw=%.2f deg' % (tx, ty, math.degrees(a)))

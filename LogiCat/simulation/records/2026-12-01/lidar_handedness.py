"""Turn left ~15 deg in place and back; compare the scan shift with the odometry yaw to check the scan handedness."""
import math, time
import numpy as np, rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = rclpy.create_node('lidar_handedness'); st = {'scans': []}
n.create_subscription(LaserScan, '/scan', lambda m: st['scans'].append(m), qos_profile_sensor_data)
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('q', m.pose.pose.orientation), 20)
pub = n.create_publisher(TwistStamped, '/cmd_vel', 10)
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
def spin(s):
    e = time.monotonic() + s
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.01)
def send(w):
    t = TwistStamped(); t.header.stamp = n.get_clock().now().to_msg(); t.header.frame_id = 'base_link'; t.twist.angular.z = w; pub.publish(t)
def snapshot():
    st['scans'].clear(); spin(1.5)
    b = np.full((len(st['scans']), 360), np.nan)
    for k, m in enumerate(st['scans']):
        for i, r in enumerate(m.ranges):
            if math.isfinite(r) and 0.25 < r < 6:
                b[k, int(round(math.degrees(m.angle_min + i*m.angle_increment))) % 360] = r
    return np.nanmedian(b, axis=0)
def turn(target):
    y0 = last = yaw(st['q']); turned = 0.
    while abs(turned) < abs(target):
        send(math.copysign(0.3 if abs(target) - abs(turned) > 0.1 else 0.15, target)); spin(0.05)
        y = yaw(st['q']); turned += (y - last + math.pi) % (2*math.pi) - math.pi; last = y
    for _ in range(5): send(0.); spin(0.05)
    spin(1.0); y = yaw(st['q']); turned += (y - last + math.pi) % (2*math.pi) - math.pi
    return math.degrees(turned)
spin(2.0)
before = snapshot()
d = turn(math.radians(15))
after = snapshot()
def cost(k):
    a, b = after, np.roll(before, -k)  # after[i] vs before[i+k]
    ok = ~np.isnan(a) & ~np.isnan(b)
    return np.mean(np.abs(a[ok] - b[ok])) if ok.sum() > 60 else np.inf
costs = {k: cost(k) for k in range(-40, 41)}
best = min(costs, key=costs.get)
print(f'odom turned {d:+.1f} deg; scan best shift {best:+d} deg (mean diff {costs[best]*100:.1f} cm; at +odom {costs[round(d)]*100:.1f} cm, at -odom {costs[-round(d)]*100:.1f} cm)')
print('handedness:', 'OK (counter-clockwise, same as REP-103)' if abs(best - d) < abs(best + d) else 'MIRRORED (scan angles run clockwise)')
back = turn(-math.radians(d))
print(f'turned back {back:+.1f} deg')

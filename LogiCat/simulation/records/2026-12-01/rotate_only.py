"""Rotate 360 deg in place (closed loop on /odom); compare with /isaac/ground_truth/pose. Args: speed (rad/s, sign = direction)."""
import math, sys, time
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
w = float(sys.argv[1])
rclpy.init(); n = rclpy.create_node('rot', parameter_overrides=[Parameter('use_sim_time', value=True)]); st = {}
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('o', m.pose.pose.orientation), 10)
n.create_subscription(PoseStamped, '/isaac/ground_truth/pose', lambda m: st.__setitem__('t', m.pose), 10)
pub = n.create_publisher(TwistStamped, '/cmd_vel', 10)
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
wrap = lambda a: (a+math.pi) % (2*math.pi) - math.pi
def spin(s):
    e = time.monotonic()+s
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.02)
def send(v):
    t = TwistStamped(); t.header.stamp = n.get_clock().now().to_msg(); t.twist.angular.z = v; pub.publish(t)
spin(2)
lo, lt, p0 = yaw(st['o']), yaw(st['t'].orientation), st['t'].position
to = tt = 0.
def acc():
    global lo, lt, to, tt
    y1, y2 = yaw(st['o']), yaw(st['t'].orientation); to += wrap(y1-lo); tt += wrap(y2-lt); lo, lt = y1, y2
while abs(to) < 2*math.pi:
    send(w if 2*math.pi-abs(to) > 0.15 else math.copysign(0.2, w)); spin(0.05); acc()
for _ in range(5): send(0.); spin(0.05)
spin(1.5); acc(); p1 = st['t'].position
print(f'w {w:+.2f} rad/s: odom {math.degrees(to):+.1f} deg, truth {math.degrees(tt):+.1f} deg, odom/truth {to/tt:.3f}, drift {math.hypot(p1.x-p0.x, p1.y-p0.y)*100:.1f} cm')

# 바퀴 방향 확인 (바퀴 떠 있음): 앞 0.05 m/s 2 s, 정지, 왼쪽 회전 0.3 rad/s 1.7 s, 정지. 2026-12-10
import math, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
rclpy.init(); n = Node('wheel_check')
pub = n.create_publisher(TwistStamped, '/cmd_vel', 10)
st = {}
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('odom', m), 10)
n.create_subscription(JointState, '/joint_states', lambda m: st.__setitem__('js', m), 10)
def spin(sec):
    t = time.time()
    while time.time() - t < sec: rclpy.spin_once(n, timeout_sec=0.02)
def snap(tag):
    spin(0.5); o = st['odom']; js = st['js']; w = dict(zip(js.name, js.position))
    q = o.pose.pose.orientation; yaw = math.degrees(2 * math.atan2(q.z, q.w))
    print(f"{tag}: odom x {o.pose.pose.position.x:+.3f} y {o.pose.pose.position.y:+.3f} yaw {yaw:+.1f}deg | wheel L {w['wheel_left_joint']:+.3f} R {w['wheel_right_joint']:+.3f} rad")
    return o.pose.pose.position.x, yaw, w['wheel_left_joint'], w['wheel_right_joint']
def drive(vx, wz, sec):
    t = time.time()
    while time.time() - t < sec:
        m = TwistStamped(); m.header.stamp = n.get_clock().now().to_msg(); m.twist.linear.x = vx; m.twist.angular.z = wz
        pub.publish(m); spin(0.1)
    for _ in range(5):
        m = TwistStamped(); m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); spin(0.1)
spin(1.5)
a = snap('시작')
print('== 앞으로 0.05 m/s 2 s'); drive(0.05, 0.0, 2.0); b = snap('앞 뒤')
print(f"   변화: odom x {b[0]-a[0]:+.3f} m, 바퀴 L {b[2]-a[2]:+.2f} R {b[3]-a[3]:+.2f} rad (둘 다 +, 약 +2.0 rad 이면 정상: 0.1 m / r 0.033)")
print('== 왼쪽 회전 0.3 rad/s 1.7 s'); drive(0.0, 0.3, 1.7); c = snap('회전 뒤')
print(f"   변화: yaw {c[1]-b[1]:+.1f} deg (+ 약 29 이면 정상), 바퀴 L {c[2]-b[2]:+.2f} R {c[3]-b[3]:+.2f} rad (L -, R + 이면 정상)")
n.destroy_node(); rclpy.shutdown()

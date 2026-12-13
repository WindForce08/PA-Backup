#!/usr/bin/env python3
"""G단계(지도 만들기)용 천천히 몰기: /cmd_vel(TwistStamped)을 정한 시간만 보내고 0으로 멈춘다.

  python3 drive.py --v 0.05 --t 2      전진 0.05 m/s로 2 s (음수면 후진)
  python3 drive.py --w 0.3 --t 3       제자리 회전 0.3 rad/s로 3 s (+ = 왼쪽, 반시계)

- 한도: |v| <= 0.08 m/s, |w| <= 0.4 rad/s, t <= 8 s (Nav2 max_speed 0.08·max_turn 0.4와 같음).
- 끝나면, 또는 Ctrl+C·SIGTERM이면 0을 0.5 s 동안 보낸다.
- /odom으로 실제로 움직인 앞뒤 거리, 옆 거리, 각도를 출력한다. 명령과 부호가 다르면 바퀴 방향(wheels_reversed)부터 본다.
- 바퀴 컨트롤러가 /cmd_vel을 바로 받는다(robot.launch.py: /diff_drive_controller/cmd_vel -> /cmd_vel, timeout 0.5 s).
"""
import argparse
import math
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

V_MAX, W_MAX, T_MAX = 0.08, 0.4, 8.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Drive(Node):
    def __init__(self):
        super().__init__('s1_drive')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.odom = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def on_odom(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def send(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = float(v)
        m.twist.angular.z = float(w)
        self.pub.publish(m)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--v', type=float, default=0.0, help='m/s')
    ap.add_argument('--w', type=float, default=0.0, help='rad/s, + = 왼쪽')
    ap.add_argument('--t', type=float, required=True, help='s')
    a = ap.parse_args()
    if abs(a.v) > V_MAX or abs(a.w) > W_MAX or not 0.0 < a.t <= T_MAX:
        sys.exit(f'한도 밖: |v| <= {V_MAX}, |w| <= {W_MAX}, 0 < t <= {T_MAX}')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Drive()
    stop = {'now': False}

    def on_signal(*_):
        stop['now'] = True
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    t0 = time.monotonic()   # wait for /odom (and for /cmd_vel to be matched) up to 10 s (12-09: Wi-Fi discovery > 3 s)
    while (n.odom is None or n.pub.get_subscription_count() == 0) and time.monotonic() - t0 < 10.0 \
            and not stop['now']:
        rclpy.spin_once(n, timeout_sec=0.1)
    start = n.odom
    if start is None:
        print('/odom을 못 받음: 움직이지 않는다 (bringup·도메인·피어 확인)')
        n.destroy_node(); rclpy.shutdown(); sys.exit(1)
    subs = n.pub.get_subscription_count()
    print(f'/cmd_vel 구독자 {subs}개. v {a.v:+.3f} m/s, w {a.w:+.3f} rad/s, {a.t:.1f} s')
    if subs == 0:
        print('구독자 없음: 움직이지 않는다')
        n.destroy_node(); rclpy.shutdown(); sys.exit(1)

    t0 = time.monotonic()
    while time.monotonic() - t0 < a.t and not stop['now']:
        n.send(a.v, a.w)
        rclpy.spin_once(n, timeout_sec=0.05)
    t1 = time.monotonic()
    while time.monotonic() - t1 < 0.5:   # stop
        n.send(0.0, 0.0)
        rclpy.spin_once(n, timeout_sec=0.05)
    t2 = time.monotonic()
    while time.monotonic() - t2 < 0.7:   # let /odom settle
        rclpy.spin_once(n, timeout_sec=0.05)
    end = n.odom
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    fwd, side = c * dx + s * dy, -s * dx + c * dy
    dyaw = math.degrees(math.atan2(math.sin(end[2] - start[2]), math.cos(end[2] - start[2])))
    print(f'{"중단됨. " if stop["now"] else ""}odom: 앞 {fwd:+.3f} m, 왼쪽 {side:+.3f} m, 회전 {dyaw:+.1f}° '
          f'(명령대로면 앞 {a.v * a.t:+.3f} m, 회전 {math.degrees(a.w * a.t):+.1f}° 근처)')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

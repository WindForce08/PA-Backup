#!/usr/bin/env python3
"""키보드로 /cmd_vel (geometry_msgs/TwistStamped) 을 보내는 작은 조종 노드.

    w : 앞으로 (속도 +)     x : 뒤로 (속도 -)
    a : 왼쪽 회전 (+)       d : 오른쪽 회전 (-)
    s / 스페이스 : 정지     q : 끝내기

키를 누를 때마다 속도가 한 단계씩 바뀌고, 그 속도를 10 Hz 로 계속 보낸다.
ros2 run handmade_gazebo teleop_key.py  (터미널 창에서 직접 실행해야 키를 읽는다)
"""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node

MAX_LIN = 0.26   # m/s  (와플 최고 속도 근처)
MAX_ANG = 1.82   # rad/s
LIN_STEP = 0.02
ANG_STEP = 0.1


class TeleopKey(Node):
    def __init__(self):
        super().__init__('teleop_key')
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.lin = 0.0
        self.ang = 0.0

    def send(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = self.lin
        msg.twist.angular.z = self.ang
        self.pub.publish(msg)

    def on_key(self, key):
        if key == 'w':
            self.lin = min(self.lin + LIN_STEP, MAX_LIN)
        elif key == 'x':
            self.lin = max(self.lin - LIN_STEP, -MAX_LIN)
        elif key == 'a':
            self.ang = min(self.ang + ANG_STEP, MAX_ANG)
        elif key == 'd':
            self.ang = max(self.ang - ANG_STEP, -MAX_ANG)
        elif key in ('s', ' '):
            self.lin = self.ang = 0.0
        else:
            return
        print(f'\r선속도 {self.lin:+.2f} m/s   각속도 {self.ang:+.2f} rad/s   ', end='', flush=True)


def read_key(timeout):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if ready else ''


def main():
    if not sys.stdin.isatty():
        sys.exit('터미널에서 직접 실행해야 합니다 (ros2 launch 안에서는 키를 읽을 수 없음).')
    saved = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = TeleopKey()
    print(__doc__)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            key = read_key(0.1)
            if key == 'q':
                break
            node.on_key(key)
            node.send()
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        node.lin = node.ang = 0.0
        node.send()  # 끝낼 때 정지 명령 한 번
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        node.destroy_node()
        rclpy.try_shutdown()
        print()


if __name__ == '__main__':
    main()

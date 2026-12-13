#!/usr/bin/env python3
"""Fake LiDAR walls + commands into a real nav2 collision_monitor, read /cmd_vel back (2026-12-11, stop zone check)."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

N = 720


def ranges_for(walls):
    """walls: list of ('x', x0) = line x=x0 for |y|<0.4, or ('y', y0) = line y=y0 for |x|<0.4."""
    out = []
    for i in range(N):
        a = -math.pi + i * 2 * math.pi / N
        c, s = math.cos(a), math.sin(a)
        best = math.inf
        for kind, v in walls:
            if kind == 'x' and abs(c) > 1e-6:
                t = v / c
                if t > 0 and abs(t * s) < 0.4:
                    best = min(best, t)
            if kind == 'y' and abs(s) > 1e-6:
                t = v / s
                if t > 0 and abs(t * c) < 0.4:
                    best = min(best, t)
        out.append(best)
    return out


class Probe(Node):
    def __init__(self):
        super().__init__('cm_probe')
        self.scan_pub = self.create_publisher(LaserScan, 'scan_filtered', qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_smoothed', 10)
        self.out = None
        self.create_subscription(TwistStamped, 'cmd_vel', lambda m: setattr(self, 'out', m), 10)

    def run(self, walls, v, w, sec=1.5):
        r = ranges_for(walls)
        self.out = None
        t0 = time.time()
        last = None
        while time.time() - t0 < sec:
            now = self.get_clock().now().to_msg()
            s = LaserScan()
            s.header.stamp = now
            s.header.frame_id = 'laser'
            s.angle_min, s.angle_increment = -math.pi, 2 * math.pi / N
            s.angle_max = s.angle_min + (N - 1) * s.angle_increment
            s.range_min, s.range_max = 0.01, 12.0
            s.ranges = r
            self.scan_pub.publish(s)
            c = TwistStamped()
            c.header.stamp = now
            c.header.frame_id = 'base_footprint'
            c.twist.linear.x, c.twist.angular.z = v, w
            self.cmd_pub.publish(c)
            end = time.time() + 0.05
            while time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.01)
            if self.out is not None:
                last = (self.out.twist.linear.x, self.out.twist.angular.z)
        return last


CASES = [  # name, walls, cmd v, cmd w, expect: 'stop' | 'pass' | 'slow'
    ('nothing, forward', [], 0.10, 0.0, 'pass'),
    ('nothing, turn', [], 0.0, 0.5, 'pass'),
    ('front wall 2.5 cm (x 0.150), forward', [('x', 0.150)], 0.05, 0.0, 'stop'),
    ('front wall 2.5 cm, turn', [('x', 0.150)], 0.0, 0.5, 'stop'),
    ('front wall 2.5 cm, backward', [('x', 0.150)], -0.05, 0.0, 'pass'),
    ('front wall 5 cm (x 0.175), forward', [('x', 0.175)], 0.05, 0.0, 'slow'),
    ('left wall 2.5 cm (y 0.185), forward', [('y', 0.185)], 0.05, 0.0, 'pass'),
    ('left wall 2.5 cm, turn', [('y', 0.185)], 0.0, 0.5, 'stop'),
    ('left wall 2.5 cm, backward', [('y', 0.185)], -0.05, 0.0, 'pass'),
    ('rear wall 2.5 cm (x -0.230), backward', [('x', -0.230)], -0.05, 0.0, 'stop'),
    ('rear wall 2.5 cm, forward', [('x', -0.230)], 0.05, 0.0, 'pass'),
    ('front wall 2.5 cm, forward arc w 0.8', [('x', 0.150)], 0.05, 0.8, 'stop'),
]


def main():
    rclpy.init()
    n = Probe()
    time.sleep(1.0)
    n.run([], 0.0, 0.0, 2.0)          # warm up (TF, discovery)
    bad = 0
    for name, walls, v, w, exp in CASES:
        got = n.run(walls, v, w)
        if got is None:
            res = 'no output'
        else:
            gv, gw = got
            zero = abs(gv) < 1e-4 and abs(gw) < 1e-4
            same = abs(gv - v) < 1e-3 and abs(gw - w) < 1e-3
            res = 'stop' if zero else ('pass' if same else 'slow')
        ok = res == exp
        bad += not ok
        print(f'{"OK " if ok else "BAD"} {name:42s} cmd ({v:+.2f},{w:+.2f}) -> {got} [{res}, want {exp}]', flush=True)
    print(f'{len(CASES) - bad}/{len(CASES)} as expected')
    rclpy.shutdown()
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""충돌 모니터 정지 영역 실물 확인 — 2026-12-11 (키트 FootprintStop velocity_polygon).

  PI_IP=<주소> source ~/GIT/LogiCat/real_2026-12-10/env.bash
  python3 ~/GIT/LogiCat/real_2026-12-11/stop_zone_check.py watch              # 영역마다 라이다 점 수 (움직이지 않음)
  python3 ~/GIT/LogiCat/real_2026-12-11/stop_zone_check.py push --v 0.03      # 1 s 동안 전진 명령 → /cmd_vel 이 0 인지
  python3 ~/GIT/LogiCat/real_2026-12-11/stop_zone_check.py push --w 0.3       # 제자리 회전
  python3 ~/GIT/LogiCat/real_2026-12-11/stop_zone_check.py push --v -0.03     # 후진

watch: /scan_filtered 점을 base_footprint 로 옮겨, 몸 거르기(몸+2 cm) 밖이고 각 정지 영역(몸+3.5 cm) 안인 점 수를 센다.
       앞 띠·뒤 띠·옆 띠·전체(turn). 4개 이상이면 그쪽으로 움직이는 명령이 멈춰야 한다 (min_points 4).
       아무것도 없는데 뒤 띠가 4 이상이면 로봇 몸이 걸린 것 → 후진이 늘 막힌다 (확인할 것).
push: control_master 등 다른 노드가 /cmd_vel_smoothed 를 내고 있으면 하지 않는다. 20 Hz 로 명령을 내고
      collision_monitor 가 낸 /cmd_vel 과 /collision_monitor_state 를 모아 '멈춤 / 감속 / 통과'로 판정한다.
      한계: |v| <= 0.05 m/s, |w| <= 0.4 rad/s, t <= 2 s. 바퀴를 띄운 채 먼저 한다.
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav2_msgs.msg import CollisionMonitorState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import Buffer, TransformListener

FOOTPRINT = (-0.205, 0.125, -0.16, 0.16)   # 키트 robot.env FOOTPRINT (x_min x_max y_min y_max)
FILTER = 0.02                              # scan_self_filter --margin
GROW = 0.035                               # localization.yaml FootprintStop footprint_grow
ACTIONS = {0: '없음', 1: 'STOP', 2: 'SLOWDOWN', 3: 'APPROACH', 4: 'LIMIT'}

ap = argparse.ArgumentParser()
ap.add_argument('mode', choices=['watch', 'push'])
ap.add_argument('--v', type=float, default=0.0)
ap.add_argument('--w', type=float, default=0.0)
ap.add_argument('--t', type=float, default=1.0)
ap.add_argument('--grow', type=float, default=GROW)
ap.add_argument('--seconds', type=float, default=0.0, help='watch: 이 시간 뒤 끝 (0 = Ctrl+C 까지)')
a = ap.parse_args()
if a.mode == 'push' and (abs(a.v) > 0.05 or abs(a.w) > 0.4 or a.t > 2.0 or a.t <= 0):
    sys.exit('push 한계: |v| <= 0.05, |w| <= 0.4, 0 < t <= 2')

x0, x1, y0, y1 = FOOTPRINT
g = a.grow


def inside(px, py, front, rear, side):
    return x0 - rear <= px <= x1 + front and y0 - side <= py <= y1 + side


def zones(px, py):
    """(앞, 뒤, 옆, 전체) 정지 영역 중 어디에 드는지. 몸 거르기 안의 점은 어디에도 안 든다."""
    if inside(px, py, FILTER, FILTER, FILTER):
        return None
    return (inside(px, py, g, 0, 0), inside(px, py, 0, g, 0),
            inside(px, py, 0, 0, g), inside(px, py, g, g, g))


class Check(Node):
    def __init__(self):
        super().__init__('stop_zone_check')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self, static_only=True)
        self.scan = None
        self.state = None
        self.outs = []
        self.create_subscription(LaserScan, 'scan_filtered', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(CollisionMonitorState, 'collision_monitor_state',
                                 lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(TwistStamped, 'cmd_vel', lambda m: self.outs.append((time.time(), m)), 10)
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel_smoothed', 10)
        self.wheel = None      # 바퀴 속도 최대 |rad/s| (push 동안), /joint_states 가 없으면 None
        self.create_subscription(JointState, 'joint_states', self.on_js, 10)

    def on_js(self, m):
        v = [abs(x) for nm, x in zip(m.name, m.velocity) if 'wheel' in nm]
        if v:
            self.wheel = max(self.wheel or 0.0, max(v))

    def lidar(self, frame):
        t = self.tf.lookup_transform('base_footprint', frame, Time()).transform
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def count(self):
        s = self.scan
        lx, ly, lyaw = self.lidar(s.header.frame_id)
        n = [0, 0, 0, 0]
        near = math.inf
        for i, r in enumerate(s.ranges):
            if not (s.range_min <= r <= s.range_max) or math.isinf(r):
                continue
            ang = lyaw + s.angle_min + i * s.angle_increment
            px, py = lx + r * math.cos(ang), ly + r * math.sin(ang)
            z = zones(px, py)
            if z is None:
                continue
            for k in range(4):
                n[k] += z[k]
            d = max(px - x1, x0 - px, py - y1, y0 - py)   # 몸 상자 밖 거리 (대략)
            near = min(near, d)
        return n, near


def spin(n, sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.02)


def main():
    rclpy.init()
    n = Check()
    spin(n, 2.0)
    if n.scan is None:
        sys.exit('/scan_filtered 가 안 옴 (Pi loc 이 떠 있는지, 도메인 31·env.bash 확인)')
    if a.mode == 'watch':
        print(f'몸 {FOOTPRINT}, 거르기 +{FILTER}, 정지 +{g}. 띠 점 수 (4 이상 = 그쪽 명령 멈춤). Ctrl+C 로 끝')
        t0 = time.time()
        try:
            while not a.seconds or time.time() - t0 < a.seconds:
                spin(n, 0.5)
                c, near = n.count()
                st = n.state
                sname = (f'{ACTIONS.get(st.action_type, st.action_type)} {st.polygon_name}' if st
                         else '(아직 없음: 명령이 들어와야 냄)')
                mark = lambda k: f'{c[k]:3d}{"*" if c[k] >= 4 else " "}'
                print(f'앞 {mark(0)} 뒤 {mark(1)} 옆 {mark(2)} 전체 {mark(3)} | 가장 가까운 점 몸 밖 '
                      f'{near * 100:5.1f} cm | 모니터 {sname}', flush=True)
        except KeyboardInterrupt:
            pass
        rclpy.shutdown()
        return
    # push
    others = [i for i in n.get_publishers_info_by_topic('/cmd_vel_smoothed') if i.node_name != 'stop_zone_check']
    if others:
        sys.exit('다른 노드가 /cmd_vel_smoothed 를 낸다: ' + ', '.join(i.node_name for i in others) +
                 ' → 그 노드(control_master, real.launch)를 끄고 다시')
    c, near = n.count()
    print(f'시작 전 띠 점 수: 앞 {c[0]} 뒤 {c[1]} 옆 {c[2]} 전체 {c[3]}, 가장 가까운 점 몸 밖 {near * 100:.1f} cm')
    n.outs.clear()
    spin(n, 0.3)
    n.wheel = None if n.wheel is None else 0.0
    # 상태는 바뀔 때만 온다: 시작 때 마지막 상태를 넣어 둔다 (멈춘 채 이어지면 새 메시지가 없음)
    states = {f'{ACTIONS.get(n.state.action_type, n.state.action_type)} {n.state.polygon_name}'} if n.state else set()
    t0 = time.time()
    while time.time() - t0 < a.t:
        m = TwistStamped()
        m.header.stamp = n.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.angular.z = a.v, a.w
        n.pub.publish(m)
        spin(n, 0.05)
        if n.state:
            states.add(f'{ACTIONS.get(n.state.action_type, n.state.action_type)} {n.state.polygon_name}')
    for _ in range(5):                     # 끝: 0 명령 (collision_monitor 는 입력이 끊기면 0 을 낸다)
        m = TwistStamped()
        m.header.stamp = n.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        n.pub.publish(m)
        spin(n, 0.05)
    outs = [(o.twist.linear.x, o.twist.angular.z) for t, o in n.outs if t - t0 < a.t]
    if not outs:
        alive = 'collision_monitor' in n.get_node_names()
        if alive:   # Nav2 는 멈춘 뒤 stop_pub_timeout 이 지나면 0 도 다시 내지 않는다 → 바퀴에 속도가 가지 않음
            print(f'결과: 멈춤  (출력 없음: 모니터가 명령을 넘기지 않음, 이미 멈춘 상태가 이어짐, 모니터 상태 '
                  f'{sorted(states) or "바뀜 없음"})')
        else:
            print(f'결과: /cmd_vel 출력 없음, 모니터 상태 {sorted(states) or "없음"}, collision_monitor 노드 '
                  f'{"있음" if alive else "없음"} (Pi loc 확인)')
    else:
        moving = [o for o in outs[2:] if abs(o[0]) > 1e-4 or abs(o[1]) > 1e-4] if len(outs) > 2 else outs
        full = [o for o in outs if abs(o[0] - a.v) < 1e-3 and abs(o[1] - a.w) < 1e-3]
        verdict = '멈춤' if not moving else ('통과' if len(full) >= len(outs) // 2 else '감속')
        mx = max(outs, key=lambda o: abs(o[0]) + abs(o[1]))
        print(f'결과: {verdict}  (명령 v {a.v:+.3f} w {a.w:+.3f}, 출력 {len(outs)}개, 가장 큰 출력 v {mx[0]:+.3f} '
              f'w {mx[1]:+.3f}, 모니터 상태 {sorted(states) or "없음"})')
    if n.wheel is not None:
        print(f'바퀴 속도 최대 {n.wheel:.2f} rad/s (/joint_states, 0.05 넘으면 실제로 돌았음)')
    rclpy.shutdown()


if __name__ == '__main__':
    main()

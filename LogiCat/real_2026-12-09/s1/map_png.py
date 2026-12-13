#!/usr/bin/env python3
"""G단계: Cartographer /map을 한 번 받아 미터 눈금이 있는 PNG로 저장한다(RViz 없이 좌표 읽기).

  python3 map_png.py [--out maps/] [--mark x,y,yaw_deg ...]

- 로봇 자세(map -> base_footprint, 없으면 base_link)를 빨간 화살표로, 지도 원점(0, 0)을 +로 그린다.
- --mark로 준 점(viewpoints·bin_poses 후보)을 번호와 함께 파란 화살표로 그린다.
- 흰색 = 빈 곳, 검정 = 벽·물체, 회색 = 모름. 눈금 0.5 m.
- 같은 이름으로 .npz(지도 배열·원점·해상도)도 남긴다.
"""
import argparse
import math
import os
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'maps'))
    ap.add_argument('--mark', nargs='*', default=[], help='x,y,yaw_deg')
    ap.add_argument('--wait', type=float, default=10.0)
    a = ap.parse_args()

    rclpy.init()
    n = Node('s1_map_png')
    got = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    n.create_subscription(OccupancyGrid, '/map', lambda m: got.setdefault('map', m), qos)
    buf = Buffer()
    TransformListener(buf, n)
    t0 = time.monotonic()
    while 'map' not in got and time.monotonic() - t0 < a.wait:
        rclpy.spin_once(n, timeout_sec=0.1)
    if 'map' not in got:
        print('/map을 못 받음 (Cartographer·도메인 확인)')
        return 1
    pose = None
    t1 = time.monotonic()
    while pose is None and time.monotonic() - t1 < 3.0:
        rclpy.spin_once(n, timeout_sec=0.1)
        for frame in ('base_footprint', 'base_link'):
            try:
                tf = buf.lookup_transform('map', frame, rclpy.time.Time(), Duration(seconds=0.2))
                q = tf.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                pose = (tf.transform.translation.x, tf.transform.translation.y, yaw, frame)
                break
            except Exception:  # noqa: BLE001
                pass
    m = got['map']
    w, h, res = m.info.width, m.info.height, m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    g = np.array(m.data, dtype=np.int16).reshape(h, w)
    img = np.full(g.shape, 0.75)
    img[(g >= 0) & (g < 25)] = 1.0
    img[g >= 65] = 0.0
    img[(g >= 25) & (g < 65)] = 0.5

    os.makedirs(a.out, exist_ok=True)
    stem = os.path.join(a.out, 'map_' + time.strftime('%H%M%S'))
    np.savez(stem + '.npz', data=g, origin=(ox, oy), resolution=res)
    ext = (ox, ox + w * res, oy, oy + h * res)
    fig, ax = plt.subplots(figsize=(9, 9 * h / max(w, 1) + 0.5), dpi=110)
    ax.imshow(img, cmap='gray', vmin=0, vmax=1, origin='lower', extent=ext, interpolation='nearest')
    ax.set_xticks(np.arange(math.floor(ext[0] * 2) / 2, ext[1] + 0.01, 0.5))
    ax.set_yticks(np.arange(math.floor(ext[2] * 2) / 2, ext[3] + 0.01, 0.5))
    ax.grid(True, color='tab:green', alpha=0.35, linewidth=0.6)
    ax.tick_params(labelsize=7)
    ax.plot(0, 0, '+', color='tab:orange', markersize=14, mew=2)
    if pose:
        ax.arrow(pose[0], pose[1], 0.15 * math.cos(pose[2]), 0.15 * math.sin(pose[2]), width=0.02, color='red')
    for i, s in enumerate(a.mark, 1):
        x, y, yd = (float(v) for v in s.split(','))
        ax.arrow(x, y, 0.12 * math.cos(math.radians(yd)), 0.12 * math.sin(math.radians(yd)), width=0.015,
                 color='tab:blue')
        ax.annotate(str(i), (x, y), color='tab:blue', fontsize=9, xytext=(4, 4), textcoords='offset points')
    known = int(np.count_nonzero(g >= 0))
    title = f'/map {w}x{h} @ {res:.3f} m, known {known * res * res:.2f} m², ' + time.strftime('%H:%M:%S')
    if pose:
        title += f'\nrobot ({pose[3]}) x {pose[0]:+.2f}, y {pose[1]:+.2f}, yaw {math.degrees(pose[2]):+.0f}°'
    ax.set_title(title, fontsize=9)
    ax.set_xlabel('x [m] (map)')
    ax.set_ylabel('y [m] (map)')
    fig.tight_layout()
    fig.savefig(stem + '.png')
    print(stem + '.png')
    print(title.replace('\n', ' | '))
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

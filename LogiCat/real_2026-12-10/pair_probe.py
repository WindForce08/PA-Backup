#!/usr/bin/env python3
"""color·깊이 압축 영상을 reliable/best_effort로 받아 개수·크기·지연·짝(slop) 수를 센다 — 2026-12-10."""
import sys, time
import rclpy, message_filters
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
rel = sys.argv[1] if len(sys.argv) > 1 else 'reliable'; dur = float(sys.argv[2]) if len(sys.argv) > 2 else 15
slop = float(sys.argv[3]) if len(sys.argv) > 3 else 0.02
q = qos_profile_sensor_data if rel == 'best_effort' else QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.RELIABLE)
rclpy.init(); n = Node('pair_probe')
st = {'c': [], 'd': [], 'pairs': 0}
def mk(k):
    def cb(m):
        now = n.get_clock().now().nanoseconds * 1e-9
        st[k].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, len(m.data), now))
    return cb
C = '/camera/color/image_raw/compressed'; D = '/camera/aligned_depth_to_color/image_raw/compressedDepth'
c = message_filters.Subscriber(n, CompressedImage, C, qos_profile=q); d = message_filters.Subscriber(n, CompressedImage, D, qos_profile=q)
c.registerCallback(mk('c')); d.registerCallback(mk('d'))
s = message_filters.ApproximateTimeSynchronizer([c, d], queue_size=10, slop=slop)
s.registerCallback(lambda a, b: st.__setitem__('pairs', st['pairs'] + 1))
t0 = time.time()
while time.time() - t0 < dur:
    rclpy.spin_once(n, timeout_sec=0.05)
for k, name in (('c', 'color'), ('d', 'depth')):
    v = st[k]
    if not v:
        print(f'{name}: 0장'); continue
    lat = sorted(x[2] - x[0] for x in v); kb = sum(x[1] for x in v) / len(v) / 1024
    print(f'{name}: {len(v)/dur:.1f} Hz, {kb:.0f} KB, 지연 중앙 {lat[len(lat)//2]:.2f} s 최대 {lat[-1]:.2f} s, {len(v)*kb*8/1024/dur:.1f} Mbit/s')
cs = {round(x[0], 3) for x in st['c']}; ds = {round(x[0], 3) for x in st['d']}
print(f'짝 (slop {slop}): {st["pairs"]}개 / {dur:.0f} s,  같은 stamp {len(cs & ds)}개')

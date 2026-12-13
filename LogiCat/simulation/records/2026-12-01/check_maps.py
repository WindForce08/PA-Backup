"""Grab /map and /global_costmap/costmap once and print value statistics."""
import collections
import sys

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

rclpy.init()
node = rclpy.create_node('check_maps')
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
got = {}
for topic in ('/map', '/global_costmap/costmap', '/global_costmap/static_layer', '/global_costmap/obstacle_layer'):
    node.create_subscription(OccupancyGrid, topic, lambda m, t=topic: got.__setitem__(t, m), qos)
end = node.get_clock().now().nanoseconds + 15e9
while len(got) < 4 and node.get_clock().now().nanoseconds < end:
    rclpy.spin_once(node, timeout_sec=0.5)
for topic in ('/map', '/global_costmap/costmap', '/global_costmap/static_layer', '/global_costmap/obstacle_layer'):
    m = got.get(topic)
    if m is None:
        print(f'{topic}: not received')
        continue
    c = collections.Counter(m.data)
    known = [v for v in m.data if v >= 0]
    print(f'{topic}: {m.info.width}x{m.info.height}, unknown={c[-1]}, free(0)={c[0]}, '
          f'1-64={sum(n for v, n in c.items() if 1 <= v <= 64)}, 65-99={sum(n for v, n in c.items() if 65 <= v <= 99)}, '
          f'100={c[100]}, max={max(known) if known else None}')
    if topic == '/map':
        print('  top /map values:', sorted(((v, n) for v, n in c.items() if v >= 50), reverse=True)[:8])
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if len(got) == 4 else 1)

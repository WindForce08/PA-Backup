#!/usr/bin/env python3
"""/detect(detect_bins=True) 한 번 → bin_tag 위치를 map 좌표로. 태그가 보는 방향과 '놓을 때 로봇이 볼 방향'(그 반대)도 출력."""
import math, sys, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from logicat_interfaces.action import Detect
import tf2_ros
from geometry_msgs.msg import PointStamped
import tf2_geometry_msgs  # noqa: F401
rclpy.init(); n = Node('tag_scan'); buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
ac = ActionClient(n, Detect, '/detect')
if not ac.wait_for_server(timeout_sec=15): print('/detect 없음'); sys.exit(2)
g = Detect.Goal(); g.detect_bins = "--bins" in sys.argv; g.frames = 0
f = ac.send_goal_async(g); rclpy.spin_until_future_complete(n, f); h = f.result()
r = h.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=120); res = r.result().result
def yaw_of(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
tb = buf.lookup_transform('map', 'base_link', rclpy.time.Time(), rclpy.duration.Duration(seconds=2))
ry = math.degrees(yaw_of(tb.transform.rotation))
print(f"로봇 map ({tb.transform.translation.x:+.2f}, {tb.transform.translation.y:+.2f}) yaw {ry:+.0f}°  fault '{res.fault.code if hasattr(res.fault,'code') else res.fault}'  검출 {len(res.detections)}개")
for d in res.detections:
    p = PointStamped(); p.header = res.header; p.header.stamp = rclpy.time.Time().to_msg(); p.point = d.position
    m = buf.transform(p, 'map', timeout=rclpy.duration.Duration(seconds=2))
    if d.object_class == 'bin_tag':
        face = (ry + math.degrees(d.yaw) + 180) % 360 - 180; place = (face + 360) % 360 - 180
        print(f"  태그 {d.tag_id}: map ({m.point.x:+.2f}, {m.point.y:+.2f})  높이 {m.point.z:.2f} m  태그가 보는 방향 {face:+.0f}°  → 놓을 때 로봇 방향 {place:+.0f}°  partial {d.partial}")
    else:
        print(f"  {d.object_class}: map ({m.point.x:+.2f}, {m.point.y:+.2f}) h {d.height:.2f}")

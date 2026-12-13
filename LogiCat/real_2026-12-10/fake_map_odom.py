#!/usr/bin/env python3
"""시험용: map -> odom 제자리 변환을 50 Hz로 낸다 (위치 추정 대용, 하드웨어 상태기계 RUN 시험에만). 2026-12-10."""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
rclpy.init(); n = Node('fake_map_odom'); b = TransformBroadcaster(n)
def tick():
    t = TransformStamped(); t.header.stamp = n.get_clock().now().to_msg()
    t.header.frame_id = 'map'; t.child_frame_id = 'odom'; t.transform.rotation.w = 1.0
    b.sendTransform(t)
n.create_timer(0.02, tick)
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass

#!/usr/bin/env python3
"""토픽마다 '받은 시각(PC) - 메시지 스탬프(Pi 등)'를 잰다 — 2026-12-10. 읽기만 한다.
값 = Wi-Fi 지연 + 발행 쪽 지연 + PC·Pi 시계 차이. 음수면 스탬프가 PC 시계보다 앞 (시계 차이 또는 앞당김).
  python3 stamp_age_probe.py            # 20 s
  python3 stamp_age_probe.py --dur 60
TF는 map->odom (AMCL, transform_tolerance 만큼 앞당김 예상)과 odom->base_footprint (imu_odom = /odom 스탬프)를 따로 본다.
"""
import argparse, statistics, time
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, JointState, BatteryState, CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_msgs.msg import TFMessage

ap = argparse.ArgumentParser(); ap.add_argument('--dur', type=float, default=20.0); a = ap.parse_args()
rclpy.init(); n = rclpy.create_node('stamp_age_probe')
ages = {}


def rec(key, stamp):
    t = n.get_clock().now().nanoseconds * 1e-9
    ages.setdefault(key, []).append(t - (stamp.sec + stamp.nanosec * 1e-9))


SD = qos_profile_sensor_data
for topic, typ in (('/scan', LaserScan), ('/joint_states', JointState), ('/battery_state', BatteryState),
                   ('/odom', Odometry), ('/camera/color/camera_info', CameraInfo)):
    n.create_subscription(typ, topic, lambda m, k=topic: rec(k, m.header.stamp), SD)
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: rec('/amcl_pose', m.header.stamp),
                      QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))


def on_tf(m):
    for tr in m.transforms:
        k = f'tf {tr.header.frame_id}->{tr.child_frame_id}'
        if k in ('tf map->odom', 'tf odom->base_footprint'):
            rec(k, tr.header.stamp)


n.create_subscription(TFMessage, '/tf', on_tf, QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
end = time.time() + a.dur
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
print(f'{"토픽":32s} {"수":>5s} {"중앙값 ms":>10s} {"최소":>8s} {"최대":>8s}')
for k in sorted(ages):
    v = ages[k]
    print(f'{k:32s} {len(v):5d} {statistics.median(v)*1000:10.0f} {min(v)*1000:8.0f} {max(v)*1000:8.0f}')
missing = [k for k in ('/scan', '/odom', '/joint_states', 'tf map->odom', 'tf odom->base_footprint') if k not in ages]
if missing:
    print('안 들어옴:', ', '.join(missing))
print('* 모든 토픽이 같이 크게 + 또는 - 면 PC·Pi 시계 차이다. map->odom 만 약 -1000 ms 면 AMCL transform_tolerance 1.0 때문이다.')
n.destroy_node(); rclpy.shutdown()

import time, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, JointState
rclpy.init(); n = rclpy.create_node('count_rx'); c = {}
def cb(k):
    def f(m): c[k] = c.get(k, 0) + 1
    return f
n.create_subscription(Image, '/camera/color/image_raw', cb('color_be'), qos_profile_sensor_data)
n.create_subscription(Image, '/camera/color/image_raw', cb('color_rel'), 5)
n.create_subscription(CameraInfo, '/camera/color/camera_info', cb('info'), qos_profile_sensor_data)
n.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', cb('depth_be'), qos_profile_sensor_data)
n.create_subscription(JointState, '/joint_states', cb('js'), 10)
t0 = time.time()
while time.time() - t0 < 30:
    rclpy.spin_once(n, timeout_sec=0.2)
print({k: v for k, v in sorted(c.items())}, 'in 30 s')
for t, ty in n.get_topic_names_and_types():
    if 'color/image_raw' in t:
        for i in n.get_publishers_info_by_topic(t): print('pub', i.node_name, i.qos_profile.reliability, i.qos_profile.durability)

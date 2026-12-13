import sys, json, time
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, JointState
out = {}
class G(Node):
    def __init__(s):
        super().__init__('fov_grab')
        s.create_subscription(CameraInfo, '/camera/color/camera_info', lambda m: out.setdefault('info', {'k': list(m.k), 'd': list(m.d), 'w': m.width, 'h': m.height, 'frame': m.header.frame_id}), qos_profile_sensor_data)
        s.create_subscription(Image, '/camera/color/image_raw', lambda m: out.setdefault('color', m), qos_profile_sensor_data)
        s.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', lambda m: out.setdefault('depth', m), qos_profile_sensor_data)
        s.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', lambda m: out.setdefault('depth', m), 5)
        s.create_subscription(JointState, '/joint_states', lambda m: out.setdefault('js', dict(zip(m.name, m.position))), 10)
rclpy.init(); n = G(); t0 = time.time()
while time.time() - t0 < 50 and not all(k in out for k in ('info', 'color', 'depth', 'js')):
    rclpy.spin_once(n, timeout_sec=0.2)
print('got', sorted(out))
c = out['color']; img = np.frombuffer(c.data, np.uint8).reshape(c.height, c.width, -1)
if c.encoding == 'rgb8': img = img[..., ::-1]
import cv2; cv2.imwrite('color.png', img)
d = out['depth']; dep = np.frombuffer(d.data, np.uint16).reshape(d.height, d.width); np.save('depth.npy', dep)
json.dump({'info': out['info'], 'js': out['js'], 'color_enc': c.encoding, 'depth_enc': d.encoding}, open('meta.json', 'w'), indent=1)
print(json.dumps(out['info'])); print({k: round(v, 4) for k, v in out['js'].items()})

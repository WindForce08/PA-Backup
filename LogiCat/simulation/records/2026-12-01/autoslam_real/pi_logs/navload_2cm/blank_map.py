RES = 0.02
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
rclpy.init(); n = rclpy.create_node('blank_map')
p = n.create_publisher(OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
m = OccupancyGrid(); m.header.frame_id = 'map'; m.info.resolution = RES
m.info.width = m.info.height = int(round(6.0 / RES))   # 6 x 6 m, about the maze
m.info.origin.position.x = m.info.origin.position.y = -3.0; m.info.origin.orientation.w = 1.0
m.data = [0] * (m.info.width * m.info.height)
def pub():
    m.header.stamp = n.get_clock().now().to_msg(); p.publish(m)
pub(); n.create_timer(2.0, pub); rclpy.spin(n)

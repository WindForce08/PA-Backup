"""Sample base z/pitch and joint motion for N wall seconds."""
import math, sys, time
import numpy as np, rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 3
rclpy.init(); n = rclpy.create_node('sample'); T, J = [], []
def on_t(m):
    q = m.pose.orientation; w, x, y, z = q.w, q.x, q.y, q.z
    T.append((m.pose.position.x, m.pose.position.y, m.pose.position.z, math.degrees(math.asin(max(-1, min(1, 2*(w*y - z*x)))))))
n.create_subscription(PoseStamped, '/isaac/ground_truth/pose', on_t, 50)
n.create_subscription(JointState, '/isaac/joint_states', lambda m: J.append(dict(zip(m.name, zip(m.position, m.velocity)))), 50)
e = time.monotonic() + dur
while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.01)
T = np.array(T)
print(f'base: x {T[:,0].min():.3f}..{T[:,0].max():.3f}  y {T[:,1].min():.3f}..{T[:,1].max():.3f}  z {T[:,2].min()*1000:.1f}..{T[:,2].max()*1000:.1f} mm  pitch {T[:,3].min():+.1f}..{T[:,3].max():+.1f} deg  ({len(T)} samples)')
for k in ['wheel_left_joint', 'wheel_right_joint', 'joint1', 'joint2', 'joint3', 'joint4']:
    p = np.array([j[k][0] for j in J]); v = np.array([j[k][1] for j in J])
    print(f'  {k:18s} pos {p.min():+.3f}..{p.max():+.3f}  vel {v.min():+.2f}..{v.max():+.2f} rad/s')

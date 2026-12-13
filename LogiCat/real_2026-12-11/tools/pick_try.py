# pick_once + 쥐는 힘 지정 + 시도 중 손목 영상 저장 (scratch, 저장소 안 건드림)
import argparse, os, time, threading, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState
from logicat_interfaces.action import ExecutePick
ap = argparse.ArgumentParser()
ap.add_argument('--class', dest='cls', default='')
ap.add_argument('--current', type=int, default=0)
ap.add_argument('--out', required=True)
a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
rclpy.init(); n = Node('pick_try'); st = {'phase': 'start', 'last': 0.0, 'grip': float('nan')}
def on_img(m):
    t = time.monotonic()
    if t - st['last'] < 0.25: return
    st['last'] = t
    open(f"{a.out}/{time.strftime('%H%M%S')}_{int(t*1000)%1000:03d}_{st['phase']}_g{st['grip']*1000:+.1f}.jpg", 'wb').write(bytes(m.data))
def on_js(m):
    if 'gripper_left_joint' in m.name: st['grip'] = m.position[m.name.index('gripper_left_joint')]
n.create_subscription(CompressedImage, '/camera/relay/color/image_raw/compressed', on_img, qos_profile_sensor_data)
n.create_subscription(JointState, '/joint_states', on_js, 10)
ex = MultiThreadedExecutor(); ex.add_node(n); threading.Thread(target=ex.spin, daemon=True).start()
cl = ActionClient(n, ExecutePick, '/execute_pick')
assert cl.wait_for_server(timeout_sec=10)
def fb(m): st['phase'] = m.feedback.phase; print(f"  phase: {m.feedback.phase}  (gripper {st['grip']:+.4f})", flush=True)
gh = cl.send_goal_async(ExecutePick.Goal(object_class=a.cls, gripper_goal_current=a.current), feedback_callback=fb)
while not gh.done(): time.sleep(0.05)
gh = gh.result(); assert gh.accepted
r = gh.get_result_async()
while not r.done(): time.sleep(0.05)
r = r.result().result
time.sleep(1.0)
print(f"result: success {r.success}, fault {r.fault.code or '-'} {r.fault.detail}, gripper {r.gripper_position:.4f} m; 지금 {st['grip']:+.4f}", flush=True)

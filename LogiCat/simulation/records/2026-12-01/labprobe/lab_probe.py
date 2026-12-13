"""lab_demo.py with a trace: base pose, yaw and wheel velocities every 24 steps (0.1 s)."""
import argparse, math, sys
from pathlib import Path
sys.path.insert(0, '/home/pa31/GIT/LogiCat/src/sim')
from isaaclab.app import add_launcher_args, launch_simulation
parser = argparse.ArgumentParser()
parser.add_argument('usd', type=Path)
parser.add_argument('--steps', type=int, default=240)
parser.add_argument('--speed', type=float, default=2.)
add_launcher_args(parser)
args = parser.parse_args()
import torch
import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
from isaaclab.utils import configclass
from lab_robot import robot_config
from isaaclab_newton.physics import NewtonCfg
cfg = sim_utils.SimulationCfg(dt=1/240, device=args.device, physics=NewtonCfg())
with launch_simulation(cfg, args):
    sim = sim_utils.SimulationContext(cfg)
    @configclass
    class S(InteractiveSceneCfg):
        ground = AssetBaseCfg(prim_path='/World/Ground', spawn=sim_utils.GroundPlaneCfg())
        waffle = robot_config(args.usd.resolve(), '{ENV_REGEX_NS}/Robot')
    scene = InteractiveScene(S(num_envs=1, env_spacing=3.))
    robot = scene['waffle']
    sim.reset()
    wheel_ids, _ = robot.find_joints('wheel_.*_joint')
    for i in range(args.steps):
        speed = args.speed if i < args.steps // 2 else 0.
        robot.actuators.target_command.set_velocity_index(value=torch.full((1, 2), speed, device=sim.device), joint_ids=wheel_ids)
        robot.write_data_to_sim(); sim.step(); robot.update(sim.get_physics_dt())
        if i % 24 == 0 or i == args.steps - 1:
            d = robot.data
            p = d.root_pos_w.torch[0].cpu().tolist(); q = d.root_quat_w.torch[0].cpu().tolist()  # w x y z
            w, x, y, z = q
            yaw = math.degrees(math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))
            pitch = math.degrees(math.asin(max(-1, min(1, 2*(w*y - z*x)))))
            wv = d.joint_vel.torch[0, wheel_ids].cpu().tolist(); wp = d.joint_pos.torch[0, wheel_ids].cpu().tolist()
            print(f'step {i:3d} cmd {speed:.1f} pos ({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f}) yaw {yaw:+6.1f} pitch {pitch:+5.1f} '
                  f'wheel vel L {wv[0]:+6.2f} R {wv[1]:+6.2f} pos L {wp[0]:+6.2f} R {wp[1]:+6.2f}', flush=True)

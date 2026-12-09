"""
Sanity check of the simulated arm (real2sim step 1): load the USD in Isaac Lab, drive the
joints to a few target poses, and compare
  * the simulated joint angles with the targets (are the drives/limits sane?), and
  * the simulated tool-point pose with kinematics.py's FK (is it the same robot?).

Run with Isaac Sim's bundled Python (from ~/IsaacLab, see isaac/README.md):
    cd ~/IsaacLab && ./_isaac_sim/python.sh "<project>/isaac/check_sim.py"
"""
import argparse
import sys
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description="Drive the simulated Dynamixel arm and compare with FK.")
add_launcher_args(parser)
args_cli = parser.parse_args()

import numpy as np  # noqa: E402
import torch  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import Articulation  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402
from isaaclab.utils.math import matrix_from_quat  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))            # arm_cfg.py
sys.path.insert(0, str(HERE.parent))     # kinematics.py, robot_config.py
import robot_config as cfg  # noqa: E402
from arm_cfg import ARM_JOINTS, DXL_ARM_CFG, TCP_BODY  # noqa: E402
from kinematics import Arm  # noqa: E402

D = np.pi / 180
# test poses in degrees: [J1..J5, gripper]
POSES = [
    [0, 0, 0, 0, 0, 0],                  # joint zero: arm pointing straight up
    [0, 50, 65, 0, -25, 0],              # HOME
    [40, -35, -40, 60, -50, -20],
    [-90, -60, 30, -45, 30, 10],
    [80, 20, -60, 120, -100, 20],         # gripper opens only to +28 since the 2026-12-09 rebuild
]
SETTLE_STEPS = 400                        # 400 x 5 ms = 2 s per pose


def main():
    sim_cfg = sim_utils.SimulationCfg(device=args_cli.device, dt=0.005)
    with launch_simulation(sim_cfg, args_cli):
        sim = SimulationContext(sim_cfg)
        ground = sim_utils.GroundPlaneCfg()
        ground.func("/World/ground", ground)
        light = sim_utils.DomeLightCfg(intensity=2000.0)
        light.func("/World/light", light)
        robot_cfg = DXL_ARM_CFG.replace(prim_path="/World/Robot") if hasattr(DXL_ARM_CFG, "replace") else DXL_ARM_CFG
        robot_cfg.prim_path = "/World/Robot"
        robot = Articulation(robot_cfg)
        sim.reset()

        arm = Arm(cfg.JOINTS, cfg.TOOL_XYZ, cfg.TOOL_RPY)
        names = robot.joint_names
        print("[check] joints in sim:", names)
        arm_ids = [names.index(n) for n in ARM_JOINTS]
        tcp_id = robot.find_bodies(TCP_BODY)[0][0]
        dt = sim.get_physics_dt()

        worst_pos, worst_joint = 0.0, 0.0
        for pose in POSES:
            target = torch.zeros(1, len(names), device=sim.device)
            for n, v in zip(ARM_JOINTS + ["gripper"], pose):
                target[0, names.index(n)] = v * D
            for _ in range(SETTLE_STEPS):
                robot.actuators.target_command.set_position_index(value=target)
                robot.write_data_to_sim()
                sim.step()
                robot.update(dt)
            q = robot.data.joint_pos.torch[0].cpu().numpy()
            # tool point from the simulator (world == base frame: the base sits at the origin)
            p_sim = robot.data.body_pos_w.torch[0, tcp_id].cpu().numpy()
            R_sim = matrix_from_quat(robot.data.body_quat_w.torch[0, tcp_id].unsqueeze(0))[0].cpu().numpy()
            # tool point from our kinematics at the joint angles the simulator actually reached
            T_fk = arm.fk(q[arm_ids])
            pos_err = np.linalg.norm(p_sim - T_fk[:3, 3]) * 1000
            rot_err = np.degrees(np.arccos(np.clip((np.trace(R_sim.T @ T_fk[:3, :3]) - 1) / 2, -1, 1)))
            track = np.degrees(np.abs(q - target[0].cpu().numpy())).max()
            worst_pos, worst_joint = max(worst_pos, pos_err), max(worst_joint, track)
            print(f"[check] pose {pose}: reached {np.round(np.degrees(q), 1).tolist()} | "
                  f"max joint error {track:.2f} deg | sim-vs-FK tool point {pos_err:.3f} mm, {rot_err:.3f} deg")
        print(f"[check] RESULT worst joint tracking error {worst_joint:.2f} deg, "
              f"worst sim-vs-FK tool error {worst_pos:.3f} mm")


if __name__ == "__main__":
    main()

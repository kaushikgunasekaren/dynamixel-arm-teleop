"""
Isaac Lab configuration for the Dynamixel arm (3 x XM430 + 3 x XL-320).

The USD comes from model/arm.urdf (tools/make_urdf.py -> Isaac Lab's convert_urdf.py), which is
generated from robot_config.py, so the simulated robot has exactly the kinematics, joint limits
and meshes the GUI and the real robot use.

Import this from an Isaac Lab script / task:
    import sys; sys.path.insert(0, "<project>/isaac")
    from arm_cfg import DXL_ARM_CFG, ARM_JOINTS, TCP_BODY

Gains are first guesses chosen to settle without overshoot with the estimated link masses;
for real2sim, tune stiffness/damping (and the masses in tools/make_urdf.py) until simulated
step responses match logged responses from the real servos.
"""
import sys
from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
from isaaclab_physx.sim.schemas import PhysxArticulationCfg, PhysxRigidBodyCfg

# model/usd/arm/arm.usda, relative to this file
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import robot_config as cfg  # noqa: E402  (HOME, the default pose below)

USD_PATH = str(Path(__file__).resolve().parents[1] / "model" / "usd" / "arm" / "arm.usda")

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]   # the IK chain, base -> wrist
GRIPPER_JOINT = "gripper"
TCP_BODY = "tcp"                    # frame between the fingertips (robot_config.TOOL_XYZ / TOOL_RPY)

DXL_ARM_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=USD_PATH,
        # bolt the base to wherever the robot is spawned (works for cloned environments too)
        fix_root_link=True,
        # The converted USD keeps the articulation root and the bodies BELOW the spawn prim
        # (/dxl_arm/Geometry/base/...), so these settings must target descendants with "/.*".
        # A bare cfg would only touch the spawn prim itself and silently do nothing: that left
        # PhysX's default self-collision ON, and the links' convex hulls then jammed J1.
        rigid_props={"/.*": [PhysxRigidBodyCfg(disable_gravity=False, max_depenetration_velocity=1.0)]},
        articulation_props={"/.*": [PhysxArticulationCfg(
            # adjacent links overlap at the joints in CAD (and convex hulls are bigger than the
            # parts), so self-collision stays off
            enabled_self_collisions=False,
            # The light bodies (1 g tcp frame, 4.6 g finger) on heavy links need extra solver
            # iterations to converge; with too few, joints drifted several degrees under gravity.
            solver_position_iteration_count=16,
            solver_velocity_iteration_count=4,
        )]},
    ),
    # start at HOME (robot_config.HOME; joint 0 is the arm pointing straight up), base at the
    # world origin. This is also the "default pose" the reach policy's actions are offsets from.
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),
        joint_pos={**{f"joint{i + 1}": float(a) for i, a in enumerate(cfg.HOME[:5])},
                   "gripper": float(cfg.HOME[5])},
    ),
    actuators={
        # XM430-W350 @ 12 V: 4.1 N*m stall torque, 46 rpm (4.8 rad/s) no-load speed
        "xm430": ImplicitActuatorCfg(
            joint_names_expr=["joint[1-3]"],
            joint_effort_limit=4.1,
            joint_velocity_limit=4.8,
            # stiff enough that gravity sag is ~0.5 deg (a Dynamixel position loop holds tightly);
            # damping ~ critical for the shoulder: 2*sqrt(k * I) with I ~ 0.03 kg*m^2
            stiffness=80.0,     # N*m/rad
            damping=3.0,        # N*m*s/rad
            # Reflected rotor inertia of the ~353:1 gearbox (estimate; tune for real2sim).
            # Real and important for servo dynamics, and it also stabilises the solver:
            # without it J1 settled ~10 deg off target with the arm stretched out.
            armature=0.01,      # kg*m^2
        ),
        # XL-320 @ 7.4 V: 0.39 N*m stall torque, 114 rpm (11.9 rad/s)
        "xl320": ImplicitActuatorCfg(
            joint_names_expr=["joint[4-5]", "gripper"],
            joint_effort_limit=0.39,
            joint_velocity_limit=11.9,
            stiffness=2.0,      # N*m/rad
            damping=0.05,       # N*m*s/rad
            armature=0.002,     # kg*m^2, XL-320 gearbox (estimate)
        ),
    },
    soft_joint_pos_limit_factor=1.0,
)

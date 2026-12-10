"""
Reach task for the Dynamixel arm: move the tool point (between the fingertips) to a random
target position. A first sim2real-style task, built on Isaac Lab's standard reach environment.

  * Observations: joint positions/velocities (relative to HOME), the target
    position in the robot's base frame, and the previous action.
  * Actions: joint position targets for joint1..joint5 (offsets from HOME, scaled).
    These are exactly what server.py sends to the real servos, so a trained policy can be
    run on the hardware through the same joint-target interface.
  * Reward: distance to target (a coarse term plus two fine-grained terms that only pay off
    within a few cm / 1 cm), and small penalties on jerky / large actions and joint speed.
  * Episodes do NOT end when the target is reached: the base reach task terminates on
    success, which taught the first policy to touch the target and then drift 1-3 cm away.
    Running the full episode (new target every 4 s) makes it learn to reach AND hold.

Position only: with 5 joints the arm can't reach an arbitrary 6-D pose, so orientation is
not tracked or required for success.

Registered as gym id "Dxl-Reach-v0" when this module is imported (isaac/train_reach.py does that).
"""
import math
import sys
from pathlib import Path

import gymnasium as gym

import isaaclab.envs.mdp as mdp
import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass, replace
from isaaclab.utils.noise import UniformNoiseCfg as Unoise
from isaaclab_physx.physics import PhysxCfg
from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg
from isaaclab_tasks.core.reach.reach_env_cfg import ReachEnvCfg

sys.path.insert(0, str(Path(__file__).resolve().parent))
from arm_cfg import ARM_JOINTS, DXL_ARM_CFG, TCP_BODY  # noqa: E402
from hold_terms import LaggedJointPositionActionCfg, tool_speed_near_target  # noqa: E402

# Target region in the robot base frame (metres). The arm faces -Y at HOME.
# Chosen 2026-12-07 for the MEASURED joint limits: the elbow stops at 69 deg, so the arm cannot
# fold in close to its base. With the forearm unrolled (J4 = 0) and 5 deg kept from every limit,
# the tool reaches 0.28-0.44 m out from the base axis at heights 0.08-0.24 m; this box sits
# inside that band (0.30-0.41 m out). A first retrain on a bigger box (x +-0.12, y -0.38..-0.24,
# z 0.08..0.26) put many targets where the elbow had to sit on its stop with the forearm rolled
# 60 deg, and the policy held them 1-7 cm off. (The original box, x +-0.15, y -0.32..-0.12,
# z 0.05..0.30, was set for the old placeholder limits.)
TARGET_X = (-0.10, 0.10)
TARGET_Y = (-0.40, -0.30)
TARGET_Z = (0.08, 0.24)
SUCCESS_RADIUS = 0.02      # m: within 2 cm of the target counts as reached


@configclass
class DxlReachEnvCfg(ReachEnvCfg):
    """Isaac Lab's reach environment, adapted to the Dynamixel arm."""

    def __post_init__(self):
        super().__post_init__()

        # --- physics: PhysX, the backend the arm model was validated on (isaac/check_sim.py).
        # The base reach env defaults to Newton; our arm_cfg only sets PhysX properties.
        self.sim.physics = PhysxCfg(bounce_threshold_velocity=0.2)

        # --- scene: our robot, on a table whose top is at z = 0 (the base frame's floor)
        self.scene.robot = replace(DXL_ARM_CFG, prim_path="{ENV_REGEX_NS}/Robot")
        self.scene.table = AssetBaseCfg(
            prim_path="{ENV_REGEX_NS}/Table",
            init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, -0.1, -0.5)),
            spawn=sim_utils.CuboidCfg(size=(0.8, 0.8, 1.0), collision_props=sim_utils.UsdPhysicsCollisionCfg()),
        )
        self.scene.env_spacing = 1.2      # the arm is small; pack the parallel copies closer

        # --- commands: random target positions, resampled every 4 s; orientation ignored
        cmd = self.commands.ee_pose
        cmd.body_name = TCP_BODY
        cmd.ranges.pos_x, cmd.ranges.pos_y, cmd.ranges.pos_z = TARGET_X, TARGET_Y, TARGET_Z
        cmd.ranges.roll = cmd.ranges.pitch = cmd.ranges.yaw = (0.0, 0.0)
        cmd.position_success_threshold = SUCCESS_RADIUS
        cmd.orientation_success_threshold = None          # position-only success

        # --- actions: joint position targets for the 5 arm joints (the gripper just holds 0)
        # ...that reach the joints late (0-2 policy steps) and at a limited speed (0.5-4 rad/s),
        # like the real arm behind the server's trajectory limiter (isaac/hold_terms.py)
        self.actions.arm_action = LaggedJointPositionActionCfg(
            asset_name="robot", joint_names=ARM_JOINTS, scale=0.5, use_default_offset=True
        )

        # --- resets: start each episode near HOME (arm_cfg's default pose) with random offsets
        # (+-0.4 rad, clamped to the joint limits). Offsets rather than the base env's scaling.
        self.events.reset_robot_joints.func = mdp.reset_joints_by_offset
        self.events.reset_robot_joints.params = {"position_range": (-0.4, 0.4), "velocity_range": (0.0, 0.0)}

        # --- domain randomisation (2026-12-09). On the real arm the policy reached 2-4 mm and then
        # bobbed up and down by +-1 cm: the real shoulder/elbow respond more slowly and sag more
        # than the simulated drives. Each episode now gets different joint gains (softer and
        # stiffer than nominal) and link masses, so the policy must hold steady on all of them
        # rather than rely on one exact (too crisp) response.
        arm = SceneEntityCfg("robot", joint_names=ARM_JOINTS)
        self.events.randomize_gains = EventTerm(
            func=mdp.randomize_actuator_gains, mode="reset",
            params={"asset_cfg": arm, "stiffness_distribution_params": (0.3, 1.2),
                    "damping_distribution_params": (0.6, 1.5), "operation": "scale",
                    "distribution": "uniform"},
        )
        self.events.randomize_mass = EventTerm(
            func=mdp.randomize_rigid_body_mass, mode="startup",
            params={"asset_cfg": SceneEntityCfg("robot", body_names=".*"),
                    "mass_distribution_params": (0.8, 1.2), "operation": "scale"},
        )

        # --- rewards
        ee = SceneEntityCfg("robot", body_names=[TCP_BODY])
        self.rewards.end_effector_position_tracking.params["asset_cfg"] = ee
        # fine-grained terms: strong gradients in the last few cm and the last cm
        self.rewards.end_effector_position_tracking_fine = RewTerm(
            func=mdp.position_command_error_tanh, weight=0.5,
            params={"asset_cfg": ee, "std": 0.02, "command_name": "ee_pose"},
        )
        self.rewards.end_effector_position_tracking_finest = RewTerm(
            func=mdp.position_command_error_tanh, weight=0.5,
            params={"asset_cfg": ee, "std": 0.005, "command_name": "ee_pose"},
        )
        # reach-and-HOLD: no success termination, so no success bonus either (it reads that term)
        self.terminations.success = None
        self.rewards.success = None
        self.rewards.end_effector_orientation_tracking = None   # 5-DOF arm: position only
        self.rewards.joint_vel.params["asset_cfg"] = SceneEntityCfg("robot", joint_names=ARM_JOINTS)

        # --- hold STILL (goal: under 1 mm of tool movement while holding on the real arm)
        # penalise tool speed near the target only, so reaching stays quick
        self.rewards.tool_speed_near_target = RewTerm(
            func=tool_speed_near_target, weight=-2.0,
            params={"asset_cfg": ee, "std": 0.02, "command_name": "ee_pose"},
        )
        # smoother actions: 4x / 5x the base env's final action-rate and joint-speed penalties
        self.curriculum.action_rate.params["weight"] = -0.02
        self.curriculum.joint_vel.params["weight"] = -0.005
        # sensor noise like the real arm's: XL-320 positions come in 0.29 deg steps, and the
        # velocities are finite differences of those (a still joint reads up to ~0.15 rad/s)
        self.observations.policy.joint_pos.noise = Unoise(n_min=-0.005, n_max=0.005)
        self.observations.policy.joint_vel.noise = Unoise(n_min=-0.15, n_max=0.15)


@configclass
class DxlReachEnvCfg_PLAY(DxlReachEnvCfg):
    """Smaller, noise-free version for watching a trained policy."""

    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 16
        self.observations.policy.enable_corruption = False


@configclass
class DxlReachPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    """PPO settings (Isaac Lab's reach defaults, sized for a small arm)."""

    num_steps_per_env = 24
    max_iterations = 600
    save_interval = 50
    experiment_name = "dxl_reach"
    run_name = ""
    actor = RslRlMLPModelCfg(
        hidden_dims=[64, 64], activation="elu", obs_normalization=False,
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=1.0),
    )
    critic = RslRlMLPModelCfg(hidden_dims=[64, 64], activation="elu", obs_normalization=False)
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2, entropy_coef=0.01,
        num_learning_epochs=8, num_mini_batches=4, learning_rate=1.0e-3, schedule="adaptive",
        gamma=0.99, lam=0.95, desired_kl=0.01, max_grad_norm=1.0,
    )


# Register the task with gymnasium so Isaac Lab's train/play entrypoints can find it.
for task_id, env_cfg in (("Dxl-Reach-v0", "DxlReachEnvCfg"), ("Dxl-Reach-Play-v0", "DxlReachEnvCfg_PLAY")):
    gym.register(
        id=task_id,
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{__name__}:{env_cfg}",
            "rsl_rl_cfg_entry_point": f"{__name__}:DxlReachPPORunnerCfg",
            "default_agent": "rsl_rl",
        },
    )
_ = math  # (math kept for ranges that use pi if orientation targets are added later)

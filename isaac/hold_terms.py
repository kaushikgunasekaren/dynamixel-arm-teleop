"""Training terms for a policy that holds STILL on the real arm (isaac/dxl_reach.py uses them).

On the real arm the reach policy got close and then moved around the target: its joint targets
reach the servos late (USB + server loop) and slowly (the server's speed/acceleration limiter,
and the servos' own response), so it overshoots and corrects. Two terms train against that:

* LaggedJointPositionAction: like Isaac Lab's JointPositionAction, but each simulated arm (per
  episode) gets a random delay of 0..max_delay policy steps and a random joint speed limit on
  its targets, so the policy learns to wait for a slow arm instead of pushing harder.
* tool_speed_near_target: a penalty on the tool's speed that only applies near the target, so
  reaching stays fast and holding has to be still.
"""
from __future__ import annotations

from collections.abc import Sequence

import torch

import isaaclab.envs.mdp as mdp
from isaaclab.envs.mdp.actions.joint_actions import JointPositionAction
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import combine_frame_transforms


class LaggedJointPositionAction(JointPositionAction):
    cfg: "LaggedJointPositionActionCfg"

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        n, d = self.num_envs, self.action_dim
        self._dt = env.physics_dt
        self._hist = self._offset.expand(n, d).clone().unsqueeze(0).repeat(cfg.max_delay + 1, 1, 1)
        self._target = self._offset.expand(n, d).clone()
        self._delay = torch.zeros(n, dtype=torch.long, device=self.device)
        self._rate = torch.full((n, 1), cfg.rate_range[1], device=self.device)
        self._rows = torch.arange(n, device=self.device)

    def process_actions(self, actions: torch.Tensor):
        super().process_actions(actions)
        self._hist = torch.roll(self._hist, 1, dims=0)        # newest at index 0
        self._hist[0] = self._processed_actions

    def apply_actions(self):
        # called every physics step: the delayed target, approached at a limited speed
        delayed = self._hist[self._delay, self._rows]
        lim = self._rate * self._dt
        self._target += (delayed - self._target).clamp(-lim, lim)
        self._asset.set_joint_position_target_index(target=self._target, joint_ids=self._joint_ids)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        super().reset(env_ids)
        if env_ids is None or isinstance(env_ids, slice):
            ids = self._rows[env_ids if isinstance(env_ids, slice) else slice(None)]
        else:
            ids = torch.as_tensor(env_ids, device=self.device, dtype=torch.long)
        if len(ids) == 0:
            return
        self._delay[ids] = torch.randint(0, self.cfg.max_delay + 1, (len(ids),), device=self.device)
        lo, hi = self.cfg.rate_range
        self._rate[ids, 0] = lo + (hi - lo) * torch.rand(len(ids), device=self.device)
        q = self._asset.data.joint_pos.torch[ids][:, self._joint_ids]   # the pose it was reset to
        self._hist[:, ids] = q
        self._target[ids] = q


@configclass
class LaggedJointPositionActionCfg(mdp.JointPositionActionCfg):
    class_type: type = LaggedJointPositionAction
    max_delay: int = 2                      # policy steps (1/30 s each)
    rate_range: tuple = (0.5, 4.0)          # rad/s limit on each joint target, sampled per episode


def tool_speed_near_target(env, command_name: str, asset_cfg: SceneEntityCfg, std: float) -> torch.Tensor:
    """|tool velocity| (m/s), weighted by 1 - tanh(distance / std): ~1 at the target, ~0 far away."""
    asset = env.scene[asset_cfg.name]
    cmd = env.command_manager.get_command(command_name)
    des_w, _ = combine_frame_transforms(asset.data.root_pos_w.torch, asset.data.root_quat_w.torch, cmd[:, :3])
    pos = asset.data.body_pos_w.torch[:, asset_cfg.body_ids][:, 0]
    vel = asset.data.body_lin_vel_w.torch[:, asset_cfg.body_ids][:, 0]
    near = 1.0 - torch.tanh(torch.linalg.norm(pos - des_w, dim=1) / std)
    return torch.linalg.norm(vel, dim=1) * near

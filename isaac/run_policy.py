"""
Sim2real bridge: run a reach policy trained in Isaac Lab on the robot through server.py.

The policy is the .npz of actor weights written by isaac/export_policy.py from a training
checkpoint (model/reach_policy.npz), evaluated here with plain NumPy. This script connects to
server.py over the same WebSocket the GUI uses, rebuilds the observation the policy saw in
training, and sends its joint targets as ordinary "joints" commands, so the server's joint
limits, speed cap and E-STOP all still apply.

  # simulated robot first:
  .venv/bin/python server.py --sim                       (terminal 1, then Enable torque in the GUI)
  .venv/bin/python isaac/run_policy.py model/reach_policy.npz --target 0.05 -0.22 0.15
  # real robot: same, with server.py on the robot; keep a hand on E-STOP (space bar in the GUI)

Observation layout (24 numbers, must match isaac/dxl_reach.py; read from the training log):
  [ joint_pos - default (6: J1..J5, gripper)  | joint_vel (6)
  | target position in the base frame (3) + target quaternion xyzw (4) | previous action (5) ]
Action (5): joint target = default (HOME) + 0.5 * action, for J1..J5.

The policy sees joint angles relative to its training default pose, robot_config.HOME
(robot_config's own 0 is the arm pointing straight up), so angles are shifted by HOME on the
way in and out.

Needs: numpy and websockets (already in the project venv)
"""
import argparse
import asyncio
import json
import time

import numpy as np
import websockets

ACTION_SCALE = 0.5         # dxl_reach.py: JointPositionActionCfg(scale=0.5, use_default_offset=True)
POLICY_HZ = 30.0           # training: sim dt 1/120 s x decimation 4
N_ARM = 5                  # actions only drive J1..J5; the gripper holds its position
# the policy's joint 0 is its training default pose = robot_config.HOME (isaac/arm_cfg.py)
import sys, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import robot_config as cfg
POLICY_ZERO = np.array(cfg.HOME, dtype=np.float32)   # [J1..J5, gripper]


class Policy:
    """The trained actor: 24 -> 64 -> ELU -> 64 -> ELU -> 5 (weights from export_policy.py)."""

    def __init__(self, path):
        self.w = dict(np.load(path))

    def __call__(self, obs):
        elu = lambda z: np.where(z > 0, z, np.expm1(z))
        h = elu(obs @ self.w["l0_weight"].T + self.w["l0_bias"])
        h = elu(h @ self.w["l1_weight"].T + self.w["l1_bias"])
        return h @ self.w["l2_weight"].T + self.w["l2_bias"]      # mean action (no exploration noise)


async def run(args):
    policy = Policy(args.policy)
    target = np.array(args.target, dtype=np.float32)
    quat = np.array([0, 0, 0, 1], dtype=np.float32)     # orientation not used by the task: identity (xyzw)
    last_action = np.zeros(N_ARM, dtype=np.float32)
    q_prev, t_prev = None, None
    qd_filt = None          # low-pass filtered joint velocity
    q_cmd_filt = None       # smoothed joint targets sent to the robot

    async with websockets.connect(args.server) as ws:
        async def latest_state():
            """Drain queued messages and return the newest 'state' (sent every 50 ms by the server)."""
            msg = json.loads(await ws.recv())
            while True:
                try:
                    nxt = json.loads(await asyncio.wait_for(ws.recv(), 0.001))
                    msg = nxt if nxt.get("type") == "state" else msg
                except asyncio.TimeoutError:
                    return msg if msg.get("type") == "state" else await latest_state()

        state = await latest_state()
        if not state["torque"]:
            raise SystemExit("Torque is off: enable it in the GUI first.")
        print(f"target {target.tolist()} m; running for {args.duration} s (Ctrl+C or E-STOP to stop)")
        t_start = time.monotonic()
        t_end = t_start + args.duration
        log = []                                                     # (time, distance) for the summary
        while time.monotonic() < t_end:
            t0 = time.monotonic()
            state = await latest_state()
            # measured, rad, [J1..J5, gripper], shifted so 0 = HOME like in training
            q = np.array(state["q"], dtype=np.float32) - POLICY_ZERO
            # joint velocity by finite difference (the server sends positions only). Positions come
            # in encoder steps (0.29 deg on an XL-320), so one step between samples looks like
            # 0.15 rad/s of motion; low-pass filter it or the policy reacts to that noise.
            qd_raw = np.zeros_like(q) if q_prev is None else (q - q_prev) / max(t0 - t_prev, 1e-3)
            q_prev, t_prev = q, t0
            qd_filt = qd_raw if qd_filt is None else args.vel_filter * qd_filt + (1 - args.vel_filter) * qd_raw
            qd = qd_filt
            obs = np.concatenate([q, qd, target, quat, last_action]).astype(np.float32)
            action = policy(obs)[:N_ARM]
            last_action = action.astype(np.float32)                 # the policy sees its RAW previous action
            q_cmd = ACTION_SCALE * action                            # default joint pose is 0
            # exponential smoothing of the targets: removes the policy's step-to-step dither
            q_cmd_filt = q_cmd if q_cmd_filt is None else args.smooth * q_cmd_filt + (1 - args.smooth) * q_cmd
            # back to robot_config's convention (0 = vertical) for the server
            await ws.send(json.dumps({"cmd": "joints", "q": (q_cmd_filt + POLICY_ZERO[:N_ARM]).tolist()}))
            tcp = np.array(state["tcp"]["xyz"])
            log.append((t0 - t_start, np.linalg.norm(tcp - target), tcp))
            print(f"\rtool {np.round(tcp * 1000, 1)} mm  distance to target {np.linalg.norm(tcp - target) * 1000:6.1f} mm", end="")
            await asyncio.sleep(max(0.0, 1 / POLICY_HZ - (time.monotonic() - t0)))
        print()
        await ws.send(json.dumps({"cmd": "stop"}))                  # hold where we are
        # summary: how well it HOLDS the target over the second half of the run
        hold = [d for t, d, _ in log if t >= args.duration / 2]
        if hold:
            # movement: how far the tool wanders while holding (largest peak-to-peak on x, y or z)
            pts = np.array([p for t, _, p in log if t >= args.duration / 2])
            move = (pts.max(0) - pts.min(0)).max()
            print(f"second half: median {np.median(hold) * 1000:.1f} mm, worst {max(hold) * 1000:.1f} mm, "
                  f"movement {move * 1000:.1f} mm")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("policy", help="policy weights (.npz) from isaac/export_policy.py")
    ap.add_argument("--target", type=float, nargs=3, default=(0.05, -0.34, 0.15),
                    help="target tool position in the base frame, metres (inside the training box)")
    ap.add_argument("--server", default="ws://localhost:8000/ws")
    ap.add_argument("--duration", type=float, default=6.0, help="seconds")
    ap.add_argument("--smooth", type=float, default=0.7,
                    help="target smoothing 0..1 (0 = off; higher = smoother but slower to respond)")
    ap.add_argument("--vel-filter", type=float, default=0.7,
                    help="velocity low-pass 0..1 (0 = raw finite difference)")
    asyncio.run(run(ap.parse_args()))

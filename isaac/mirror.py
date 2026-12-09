"""
Live Isaac Sim mirror of the real arm, for demos.

Connects to server.py's WebSocket (the same state stream the GUI gets, 20 times a second) and
makes the simulated arm copy the real one: joints from the measured servo positions, plus a
red sphere on the GUI's IK target while the arm is still on its way there. It only listens:
the robot is driven from the GUI (laptop or phone), so the mirror can be opened and closed at
any time without touching the arm.

    # terminal 1: the robot server (Bluetooth or USB; --lan lets a phone open the GUI)
    .venv/bin/python server.py --ble --lan
    # terminal 2: the mirror (Isaac Sim's Python, from ~/IsaacLab, see isaac/README.md)
    cd ~/IsaacLab && ./_isaac_sim/python.sh "<project>/isaac/mirror.py" --viz kit

tools/demo.sh starts both.

Options:
    --server ws://host:8000/ws   another laptop's server (default: this one)
    --source meas|cmd            meas (default): where the servos ARE (read back from the arm);
                                 cmd: the smoothed trajectory being SENT (50 Hz, smoother, a
                                 few tenths of a second ahead of the real arm)
    --smooth 0.1                 time constant (s) of the display filter. Over Bluetooth the
                                 servo positions come back at ~7 Hz; the filter hides the steps.
"""
import argparse
import asyncio
import functools
import json
import math
import sys
import threading
import time
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

print = functools.partial(print, flush=True)   # noqa: A001  (log lines show up at once, even in a file)

parser = argparse.ArgumentParser(description="Mirror the real Dynamixel arm in Isaac Sim.")
parser.add_argument("--server", default="ws://localhost:8000/ws", help="server.py WebSocket URL")
parser.add_argument("--source", choices=("meas", "cmd"), default="meas",
                    help="meas = measured servo positions, cmd = commanded trajectory")
parser.add_argument("--smooth", type=float, default=0.1, help="display filter time constant (s)")
add_launcher_args(parser)
args_cli = parser.parse_args()

# Kit is up from here on: Isaac Lab / USD imports must come after launch_simulation's parser setup
import numpy as np  # noqa: E402
import torch  # noqa: E402
import websockets  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import Articulation  # noqa: E402
from isaaclab.markers import VisualizationMarkers  # noqa: E402
from isaaclab.markers.config import SPHERE_MARKER_CFG  # noqa: E402
from isaaclab.sim import SimulationContext  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))            # arm_cfg.py
sys.path.insert(0, str(HERE.parent))     # robot_config.py
import robot_config as cfg  # noqa: E402
from arm_cfg import ARM_JOINTS, DXL_ARM_CFG, GRIPPER_JOINT  # noqa: E402


# ------------------------------------------------------------------ server connection
class StateFeed:
    """Keeps the newest 'state' message from server.py, read in a background thread so the
    render loop never waits on the network. Reconnects by itself if the server restarts."""

    def __init__(self, url):
        self.url = url
        self.lock = threading.Lock()
        self.state = None          # newest state message (dict), or None before the first one
        self.stamp = 0.0           # time.monotonic() when it arrived
        self.status = "connecting"
        threading.Thread(target=lambda: asyncio.run(self._run()), daemon=True).start()

    async def _run(self):
        while True:
            try:
                async with websockets.connect(self.url, max_size=None) as ws:
                    self.status = "connected"
                    print(f"[mirror] connected to {self.url}")
                    async for raw in ws:
                        msg = json.loads(raw)
                        if msg.get("type") == "state":
                            with self.lock:
                                self.state, self.stamp = msg, time.monotonic()
            except Exception as e:                      # server not up yet / restarted
                if self.status != "waiting":
                    print(f"[mirror] no server at {self.url} ({e.__class__.__name__}); retrying...")
                self.status = "waiting"
                await asyncio.sleep(1.0)

    def latest(self):
        with self.lock:
            return self.state, self.stamp


def main():
    feed = StateFeed(args_cli.server)
    # 60 Hz is plenty for a display; physics only has to hold the pose we write each step
    sim_cfg = sim_utils.SimulationCfg(device=args_cli.device, dt=1.0 / 60.0)
    with launch_simulation(sim_cfg, args_cli):
        sim = SimulationContext(sim_cfg)
        ground = sim_utils.GroundPlaneCfg()
        ground.func("/World/ground", ground)
        light = sim_utils.DomeLightCfg(intensity=2500.0)
        light.func("/World/light", light)
        robot_cfg = DXL_ARM_CFG.replace(prim_path="/World/Robot") if hasattr(DXL_ARM_CFG, "replace") else DXL_ARM_CFG
        robot_cfg.prim_path = "/World/Robot"
        robot = Articulation(robot_cfg)
        # IK target marker: a small red sphere, shown only while the arm is still getting there
        marker_cfg = SPHERE_MARKER_CFG.replace(prim_path="/Visuals/target")
        marker_cfg.markers["sphere"].radius = 0.012
        target_marker = VisualizationMarkers(marker_cfg)
        sim.reset()
        # look at the arm from the front-left, a little above the table (the arm reaches along -Y)
        sim.set_camera_view(eye=(0.55, -0.75, 0.45), target=(0.0, -0.2, 0.15))

        names = robot.joint_names
        # robot_config order [J1..J5, gripper] -> simulator joint order
        ids = [names.index(n) for n in ARM_JOINTS + [GRIPPER_JOINT]]
        n_joints = len(names)
        dt = sim.get_physics_dt()
        alpha = 1.0 if args_cli.smooth <= 0 else 1.0 - math.exp(-dt / args_cli.smooth)
        shown = np.array(cfg.HOME, dtype=np.float32)        # what is on screen now
        last_note, hide = 0.0, np.array([[0.0, 0.0, -10.0]])   # marker parked out of sight
        last_report = 0.0

        while sim.is_running():
            state, stamp = feed.latest()
            if state is not None:
                key = "q_cmd" if args_cli.source == "cmd" and "q_cmd" in state else "q"
                goal = np.array(state[key], dtype=np.float32)
                shown += alpha * (goal - shown)                 # first-order display filter
                # IK target marker: tool point of the target pose, if the arm isn't there yet
                tgt = np.array(state["target_frames"][-1])[:3, 3]
                tcp = np.array(state["tcp"]["xyz"])
                target_marker.visualize(translations=(tgt[None] if np.linalg.norm(tgt - tcp) > 0.005
                                                      else hide))
                if time.monotonic() - last_report > 5.0:      # a heartbeat in the terminal
                    print("[mirror] showing (deg)", np.round(np.degrees(shown), 1).tolist(),
                          "torque on" if state.get("torque") else "torque off")
                    last_report = time.monotonic()
                age = time.monotonic() - stamp
                if age > 2.0 and time.monotonic() - last_note > 5.0:
                    print(f"[mirror] no update from the server for {age:.0f} s")
                    last_note = time.monotonic()
            # Write the pose straight into the simulator (a kinematic copy: no lag, no sag) and
            # hold it with the joint drives so gravity doesn't pull it off between writes.
            q = torch.zeros(1, n_joints, device=sim.device)
            q[0, ids] = torch.as_tensor(shown, device=sim.device)
            robot.write_joint_position_to_sim_index(position=q)
            robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q))
            robot.actuators.target_command.set_position_index(value=q)
            robot.write_data_to_sim()
            sim.step()
            robot.update(dt)


if __name__ == "__main__":
    main()

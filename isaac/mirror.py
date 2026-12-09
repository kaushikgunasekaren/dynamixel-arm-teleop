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
parser.add_argument("--screenshot", help="save the viewport to this PNG after ~10 s, then exit (for checking the scene)")
parser.add_argument("--screenshot-after", type=float, default=10.0, help="seconds after connecting")
parser.add_argument("--plain", action="store_true", help="bare grid scene (no table, props or trail)")
parser.add_argument("--trail", type=float, default=6.0, help="seconds of tool-tip trail to show (0 = off)")
add_launcher_args(parser)
args_cli = parser.parse_args()

# Kit is up from here on: Isaac Lab / USD imports must come after launch_simulation's parser setup
import numpy as np  # noqa: E402
import torch  # noqa: E402
import websockets  # noqa: E402

import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.assets import Articulation  # noqa: E402
from isaaclab.markers import VisualizationMarkers  # noqa: E402
from isaaclab.markers.config import CUBOID_MARKER_CFG, SPHERE_MARKER_CFG  # noqa: E402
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


BLOCK = 0.025                                # the 25 mm block (show.BLOCK)
BLOCK_HOME = np.array([0.15, -0.22, BLOCK / 2])   # centred on the green pick pad
BLOCK_YAW = math.radians(45)                 # turned 45 deg on the pad, like the real block
GRIP_CLOSING, GRIP_OPENING = -20 * math.pi / 180, -5 * math.pi / 180   # gripper target thresholds


def quat_xyzw(R):
    """Rotation matrix -> quaternion (x, y, z, w): Isaac Lab 3's order (markers included)."""
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return np.array([x, y, z, w])


class Block:
    """The 25 mm block, picked up kinematically: when the gripper is told to close with the
    fingertips around the block, it rides along with the tool; when the gripper opens it
    drops flat onto the table where it was let go. Each new show, and the GUI's Home button,
    put it back on the pick pad."""

    def __init__(self):
        cfg_ = CUBOID_MARKER_CFG.replace(prim_path="/Visuals/block")
        cfg_.markers["cuboid"].size = (BLOCK, BLOCK, BLOCK)
        cfg_.markers["cuboid"].visual_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.95, 0.45, 0.08), roughness=0.45)
        self.marker = VisualizationMarkers(cfg_)
        self.was_home = True               # don't reset on the first state if already at HOME
        self.reset()

    def reset(self):
        self.T = np.eye(4)
        c, s_ = math.cos(BLOCK_YAW), math.sin(BLOCK_YAW)
        self.T[:3, :3] = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
        self.T[:3, 3] = BLOCK_HOME
        self.held, self.rel = False, None

    def update(self, state):
        T_tool = np.array(state["frames"][-1])          # the measured arm's tool frame
        grip_target = state["q_target"][-1]
        show = state.get("show") or {}
        if show.get("running") and show.get("title") == "Waking up" and not self.held:
            self.reset()
        # the GUI's Home button resets the block too: the arm's target switching to HOME
        # (outside the show, whose last move is also HOME) puts it back on the pick pad
        home = np.max(np.abs(np.array(state["q_target"][:5]) - np.array(cfg.HOME[:5]))) < 0.5 * math.pi / 180
        if home and not self.was_home and not show.get("running"):
            self.reset()
        self.was_home = home
        if not self.held and grip_target < GRIP_CLOSING:
            d = T_tool[:3, 3] - self.T[:3, 3]
            if np.linalg.norm(d[:2]) < 0.03 and -0.01 < d[2] < 0.03:   # fingertips around it
                self.held, self.rel = True, np.linalg.inv(T_tool) @ self.T
        if self.held:
            self.T = T_tool @ self.rel
            if grip_target > GRIP_OPENING:              # let go: drop flat onto the table
                yaw = math.atan2(self.T[1, 0], self.T[0, 0])
                c, s_ = math.cos(yaw), math.sin(yaw)
                self.T[:3, :3] = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
                self.T[2, 3] = BLOCK / 2
                self.held = False
        self.marker.visualize(translations=self.T[:3, 3][None], orientations=quat_xyzw(self.T[:3, :3])[None])


def build_stage():
    """A small studio: the arm on a wooden tabletop over a dark floor, soft three-point
    lighting, and the show's pick (green) and place (blue) pads. Shapes only (no asset
    downloads), visual only (no colliders: the mirror poses the arm kinematically)."""
    look = lambda rgb, rough=0.6, metal=0.0: sim_utils.PreviewSurfaceCfg(
        diffuse_color=rgb, roughness=rough, metallic=metal)
    table_top = 0.0                       # the base plate's underside = base frame origin (show.TABLE_Z)
    parts = {
        "/World/Studio/floor": (sim_utils.CuboidCfg(size=(8.0, 8.0, 0.02), visual_material=look((0.07, 0.075, 0.085), 0.9)),
                                (0.0, 0.0, table_top - 0.75 - 0.01)),
        "/World/Studio/table": (sim_utils.CuboidCfg(size=(1.0, 0.75, 0.035), visual_material=look((0.42, 0.27, 0.16), 0.55)),
                                (0.0, -0.12, table_top - 0.0175)),
        "/World/Studio/mat": (sim_utils.CuboidCfg(size=(0.6, 0.42, 0.002), visual_material=look((0.13, 0.15, 0.18), 0.8)),
                              (0.0, -0.2, table_top + 0.001)),
        "/World/Studio/pick_pad": (sim_utils.CylinderCfg(radius=0.035, height=0.003, visual_material=look((0.2, 0.75, 0.35), 0.4)),
                                   (0.15, -0.22, table_top + 0.0035)),
        "/World/Studio/place_pad": (sim_utils.CylinderCfg(radius=0.035, height=0.003, visual_material=look((0.25, 0.45, 0.95), 0.4)),
                                    (-0.15, -0.22, table_top + 0.0035)),
    }
    # dark backdrop walls behind the arm (the camera looks from the front right)
    wall = look((0.09, 0.1, 0.12), 0.95)
    parts["/World/Studio/wall_back"] = (sim_utils.CuboidCfg(size=(8.0, 0.05, 4.0), visual_material=wall), (0.0, 2.5, 1.2))
    parts["/World/Studio/wall_left"] = (sim_utils.CuboidCfg(size=(0.05, 8.0, 4.0), visual_material=wall), (-2.5, 0.0, 1.2))
    for i, (x, y) in enumerate(((0.47, 0.22), (-0.47, 0.22), (0.47, -0.5), (-0.47, -0.5))):
        parts[f"/World/Studio/leg{i}"] = (sim_utils.CuboidCfg(size=(0.04, 0.04, 0.73), visual_material=look((0.2, 0.2, 0.22), 0.4, 0.6)),
                                         (x, y, table_top - 0.035 - 0.365))
    for path, (c, pos) in parts.items():
        c.func(path, c, translation=pos)
    lights = {
        "/World/Studio/dome": (sim_utils.DomeLightCfg(intensity=450.0, color=(0.75, 0.8, 0.9), visible_in_primary_ray=False), (0, 0, 0)),
        "/World/Studio/key": (sim_utils.SphereLightCfg(intensity=60000.0, radius=0.25, color=(1.0, 0.95, 0.88)), (0.9, -1.1, 1.3)),
        "/World/Studio/fill": (sim_utils.SphereLightCfg(intensity=15000.0, radius=0.4, color=(0.8, 0.88, 1.0)), (-1.2, -0.8, 0.8)),
        "/World/Studio/rim": (sim_utils.SphereLightCfg(intensity=40000.0, radius=0.2, color=(0.7, 0.85, 1.0)), (0.0, 1.0, 1.0)),
    }
    for path, (c, pos) in lights.items():
        c.func(path, c, translation=pos)


def main():
    feed = StateFeed(args_cli.server)
    # 60 Hz is plenty for a display; physics only has to hold the pose we write each step
    sim_cfg = sim_utils.SimulationCfg(device=args_cli.device, dt=1.0 / 60.0)
    with launch_simulation(sim_cfg, args_cli):
        sim = SimulationContext(sim_cfg)
        if args_cli.plain:
            ground = sim_utils.GroundPlaneCfg()
            ground.func("/World/ground", ground)
            light = sim_utils.DomeLightCfg(intensity=2500.0)
            light.func("/World/light", light)
        else:
            build_stage()
        robot_cfg = DXL_ARM_CFG.replace(prim_path="/World/Robot") if hasattr(DXL_ARM_CFG, "replace") else DXL_ARM_CFG
        robot_cfg.prim_path = "/World/Robot"
        robot = Articulation(robot_cfg)
        # IK target marker: a small red sphere, shown only while the arm is still getting there
        marker_cfg = SPHERE_MARKER_CFG.replace(prim_path="/Visuals/target")
        marker_cfg.markers["sphere"].radius = 0.012
        target_marker = VisualizationMarkers(marker_cfg)
        # tool-tip trail: small glowing dots along the last few seconds of motion
        trail_cfg = SPHERE_MARKER_CFG.replace(prim_path="/Visuals/trail")
        trail_cfg.markers["sphere"].radius = 0.0035
        trail_cfg.markers["sphere"].visual_material = sim_utils.PreviewSurfaceCfg(
            diffuse_color=(0.0, 0.75, 1.0), emissive_color=(0.0, 0.5, 0.9))
        trail_marker = VisualizationMarkers(trail_cfg)
        trail, trail_len = [], int(args_cli.trail * 20)       # sampled at ~20 Hz
        block = None if args_cli.plain else Block()
        sim.reset()
        # look at the arm from the front-left, a little above the table (the arm reaches along -Y)
        sim.set_camera_view(eye=(0.62, -0.88, 0.5), target=(0.0, -0.12, 0.2))

        names = robot.joint_names
        # robot_config order [J1..J5, gripper] -> simulator joint order
        ids = [names.index(n) for n in ARM_JOINTS + [GRIPPER_JOINT]]
        n_joints = len(names)
        dt = sim.get_physics_dt()
        alpha = 1.0 if args_cli.smooth <= 0 else 1.0 - math.exp(-dt / args_cli.smooth)
        shown = np.array(cfg.HOME, dtype=np.float32)        # what is on screen now
        last_note, hide = 0.0, np.array([[0.0, 0.0, -10.0]])   # marker parked out of sight
        last_report = 0.0
        frame = 0

        while sim.is_running():
            state, stamp = feed.latest()
            if state is not None:
                key = "q_cmd" if args_cli.source == "cmd" and "q_cmd" in state else "q"
                goal = np.array(state[key], dtype=np.float32)
                shown += alpha * (goal - shown)                 # first-order display filter
                # IK target marker: tool point of the target pose, if the arm isn't there yet
                tgt = np.array(state["target_frames"][-1])[:3, 3]
                pol = state.get("policy") or {}
                if pol.get("on") and pol.get("target"):
                    tgt = np.array(pol["target"])              # policy mode: show its target point
                tcp = np.array(state["tcp"]["xyz"])
                target_marker.visualize(translations=(tgt[None] if np.linalg.norm(tgt - tcp) > 0.005
                                                      else hide))
                if block is not None:
                    block.update(state)
                # trail: the displayed arm's tool point (FK from the server's frames)
                if trail_len and frame % 3 == 0:
                    if not trail or np.linalg.norm(tcp - trail[-1]) > 0.002:
                        trail.append(tcp.copy())
                    elif len(trail) > 1:
                        trail.pop(0)                             # fade out while still
                    del trail[:-trail_len]
                    trail_marker.visualize(translations=np.array(trail if trail else hide))
                frame += 1
                if args_cli.screenshot and frame == int(args_cli.screenshot_after * 60):
                    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
                    capture_viewport_to_file(get_active_viewport(), args_cli.screenshot)
                if args_cli.screenshot and frame == int(args_cli.screenshot_after * 60) + 60:
                    print(f"[mirror] saved {args_cli.screenshot}")
                    break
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

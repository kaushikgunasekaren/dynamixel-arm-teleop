"""
Local web server: browser GUI <-> WebSocket <-> kinematics <-> Dynamixel bus.

Data flow
---------
  browser (static/index.html)
     |  WebSocket /ws: JSON commands in ("joints", "teleop", "torque", ...),
     |                 a "state" message out every 50 ms
  server.py
     |  handle(): turns a command into joint targets (running IK when needed)
     |  Controller: a 50 Hz thread that walks the commanded position toward the target
     |              at a limited speed and streams it to the servos
  dxl_bus.py (real servos through the OpenRB-150 over USB), ble_bus.py (the same servos
  over Bluetooth via the XIAO ESP32-S3 bridge) or SimBus (no hardware)

Joint vector convention: [J1..J5, gripper]. The first arm.n (= 5) entries form the
kinematic chain used for FK/IK; the last one is the gripper, which is commanded
separately and never used to aim the tool.

Run:  .venv/bin/python server.py           real robot on robot_config.PORT
      .venv/bin/python server.py --sim     no hardware
      .venv/bin/python server.py --lan     also reachable from phones/laptops on the network
      .venv/bin/python server.py --bench   loose servos only: limits = full servo travel
      .venv/bin/python server.py --ble     drive the arm over Bluetooth (ESP32 "DXL-Arm")
                                           instead of the USB cable; works in any browser
Then open http://localhost:8000
"""
from __future__ import annotations

import argparse
import asyncio
import importlib
import json
import os
import secrets
import socket
import threading
import time
from pathlib import Path

import numpy as np
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

import robot_config as cfg
from motion import smooth_step, stopping_point, sync_limits
from dxl_bus import DxlBus, SimBus, BusError
from kinematics import Arm, pose_to_T, T_to_pose
from show import Show
from policy_mode import PolicyMode

ROOT = Path(__file__).parent
# The arm's kinematic model (5 joints + tool point). Rebuilt in main() for --bench,
# because bench mode widens the joint limits that the IK clamps to.
arm = Arm(cfg.JOINTS, cfg.TOOL_XYZ, cfg.TOOL_RPY)


def servo_limits():
    """Lower/upper limits for the full servo vector: arm joints, then the gripper."""
    return (np.array([s["limits"][0] for s in cfg.SERVOS]),
            np.array([s["limits"][1] for s in cfg.SERVOS]))


# Limits for every servo, used to clamp targets and to check before enabling torque
LO, HI = servo_limits()
G = arm.n                     # index of the gripper in the servo vector (after the arm joints)
DEG = np.pi / 180


class Controller:
    """Owns the bus. A background thread streams interpolated goals at CONTROL_HZ."""

    def __init__(self, bus):
        self.bus = bus
        # Two locks: `lock` guards the shared state below (read by the web handlers),
        # `bus_lock` makes sure only one thread talks on the serial port at a time.
        self.lock = threading.Lock()       # protects state
        self.bus_lock = threading.Lock()   # serialises serial-port access
        # Three joint vectors (radians, [J1..J5, gripper]):
        #   q_meas   - last positions read back from the servos
        #   q_cmd    - what is being sent right now (moves toward q_target at a capped speed)
        #   q_target - where the user/IK wants the arm to go
        self.q_meas = np.array(bus.read_positions(), dtype=float)
        self.q_cmd = self.q_meas.copy()      # what we are sending right now
        self.q_target = self.q_meas.copy()   # where we are heading
        self.v_cmd = np.zeros_like(self.q_cmd)   # joint speeds of the smoothed trajectory (rad/s)
        self.torque_on = False               # servos start limp; the user enables torque
        self.speed_scale = 0.5               # GUI speed slider, fraction of MAX_JOINT_SPEED
        self.status = bus.read_status()      # temperature/voltage/errors, refreshed ~1 Hz
        self.last_error = ""                 # shown in the GUI's status pill
        self.grip_stall = 0.0                # seconds the gripper has been straining (stall guard)
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        """The control loop: read positions, step toward the target, write goals."""
        dt = 1.0 / cfg.CONTROL_HZ
        n = 0
        while self.running:
            t0 = time.monotonic()
            try:
                with self.bus_lock:
                    q = np.array(self.bus.read_positions(), dtype=float)
                    # gripper load for the stall guard (real servos only; not over BLE/sim)
                    load = (self.bus.read_load(G) if self.torque_on and hasattr(self.bus, "read_load")
                            else None)
                with self.lock:
                    self.q_meas = q
                    if self.torque_on:
                        self._grip_guard(q, load, dt)
                        # Step along an acceleration-limited trajectory toward the target
                        # (motion.py): every joint ramps up, cruises at the speed limit and
                        # brakes into the target, however far or fast the target jumps
                        # (e.g. a fast drag of the teleop gizmo).
                        vmax, amax = self.limits()
                        if cfg.SYNC_JOINTS:
                            # arm joints start and finish together (the gripper moves on its own)
                            vmax, amax = sync_limits(self.q_cmd, self.v_cmd, self.q_target,
                                                     vmax, amax, n=arm.n,
                                                     min_share=cfg.SYNC_MIN_SHARE)
                        self.q_cmd, self.v_cmd = smooth_step(self.q_cmd, self.v_cmd, self.q_target,
                                                             vmax, amax, dt)
                        self.q_cmd = np.clip(self.q_cmd, LO, HI)
                        goal = self.q_cmd.copy()
                    else:
                        # follow the arm when limp so enabling torque doesn't jump
                        self.q_cmd = q.copy()
                        self.q_target = q.copy()
                        self.v_cmd[:] = 0.0
                        goal = None
                with self.bus_lock:
                    if goal is not None:
                        self.bus.write_goals(goal)
                    if n % cfg.CONTROL_HZ == 0:  # ~1 Hz diagnostics
                        self.status = self.bus.read_status()
                self.last_error = ""
            except BusError as e:
                # a missed packet etc.: report it and keep going on the next tick
                self.last_error = str(e)
            except Exception as e:  # never let the control thread die silently
                self.last_error = f"control loop error: {e!r}"
            n += 1
            # sleep for whatever is left of this tick so the loop runs at CONTROL_HZ
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

    def _grip_guard(self, q, load, dt):
        """Stop the gripper squeezing before its XL-320 trips overload (see robot_config).

        Called with self.lock held. If the jaw has been pushing hard (|load| above
        GRIP_STALL_LOAD) for GRIP_STALL_TIME while still short of its target, something is
        in the way: re-aim the jaw at its measured position plus GRIP_SQUEEZE (or exactly at
        it, if it is still straining at that). Any later command, open or close, works as
        usual; closing on the object again just stalls and re-grips."""
        if load is None:
            return
        short = self.q_target[G] - q[G]                  # how far the jaw still wants to go
        if abs(load) > cfg.GRIP_STALL_LOAD and abs(short) > 0.5 * DEG:
            self.grip_stall += dt
        else:
            self.grip_stall = 0.0
        if self.grip_stall >= cfg.GRIP_STALL_TIME:
            squeeze = cfg.GRIP_SQUEEZE if abs(short) > cfg.GRIP_SQUEEZE + 0.5 * DEG else 0.0
            hold = float(np.clip(q[G] + np.sign(short) * squeeze, LO[G], HI[G]))
            self.q_target[G] = self.q_cmd[G] = hold
            self.v_cmd[G] = 0.0
            self.grip_stall = 0.0
            print(f"gripper stalled (load {load:+.2f}) at {np.degrees(q[G]):.0f} deg: "
                  f"holding at {np.degrees(hold):.0f} deg")

    def reboot_faulted(self):
        """Reboot every servo reporting a hardware error (e.g. overload), without
        restarting the server or dropping the arm. Each comes back holding where it is."""
        if not hasattr(self.bus, "faulted"):
            raise BusError("Reboot is not available over Bluetooth")
        with self.bus_lock:
            bad = self.bus.faulted()
            for i in bad:
                self.bus.reboot(i)
            if bad:
                q = np.array(self.bus.read_positions(), dtype=float)
                with self.lock:
                    for i in bad:
                        qi = float(np.clip(q[i], LO[i], HI[i]))
                        self.q_meas[i] = self.q_cmd[i] = self.q_target[i] = qi
                        self.v_cmd[i] = 0.0
                    if self.torque_on:
                        for i in bad:
                            self.bus.torque_one(i, True)
            self.status = self.bus.read_status()
        return [cfg.SERVOS[i]["name"] for i in bad]

    # ---- commands
    def set_torque(self, on):
        """Enable or disable torque on every servo (disable = the E-STOP path)."""
        if not on:  # E-stop path: no reads, just cut torque on every servo
            with self.bus_lock, self.lock:
                self.torque_on = False       # stop the loop writing goals first
                self.bus.torque(False)
            return
        with self.bus_lock, self.lock:
            q = np.array(self.bus.read_positions(), dtype=float)
            if on:
                # Refuse if any joint is outside its configured range: enabling torque and
                # then clamping the target would swing that joint a long way.
                bad = [f"{s['name']} at {np.degrees(q[i]):.0f}°" for i, s in enumerate(cfg.SERVOS)
                       if not LO[i] - 1e-3 <= q[i] <= HI[i] + 1e-3]
                if bad:
                    raise BusError("Torque refused, outside joint limits (calibrate robot_config.py "
                                   "or move by hand): " + ", ".join(bad))
            # hold exactly where the arm is, so turning torque on causes no motion
            self.q_meas, self.q_cmd, self.q_target = q, q.copy(), q.copy()
            self.v_cmd = np.zeros_like(q)
            self.bus.torque(on)
            self.torque_on = on

    def set_target(self, q):
        """q may be the full servo vector or just the arm joints (gripper unchanged)."""
        q = np.asarray(q, float)
        with self.lock:
            full = self.q_target.copy()
            full[:len(q)] = q                         # overwrite only the joints given
            self.q_target = np.clip(full, LO, HI)     # never aim outside the limits
            return self.q_target.copy()

    def set_gripper(self, value):
        """Set only the gripper target (the entry right after the arm joints)."""
        with self.lock:
            self.q_target[arm.n] = np.clip(value, LO[arm.n], HI[arm.n])

    def limits(self):
        """Speed and acceleration limits for the trajectory, scaled by the speed slider."""
        vmax = np.full(len(cfg.SERVOS), cfg.MAX_JOINT_SPEED * self.speed_scale)
        amax = np.full(len(cfg.SERVOS), cfg.MAX_JOINT_ACCEL * self.speed_scale)
        # the XL-320s jitter when slow: keep them at least this quick (robot_config)
        vmax[XL] = np.maximum(vmax[XL], cfg.XL320_MIN_SPEED)
        amax[XL] = np.maximum(amax[XL], cfg.XL320_MIN_ACCEL)
        return vmax, amax

    def stop(self):
        """Stop as soon as possible without a jolt: brake at the acceleration limit."""
        with self.lock:
            _, amax = self.limits()
            self.q_target = np.clip(stopping_point(self.q_cmd, self.v_cmd, amax, 1.0 / cfg.CONTROL_HZ),
                                    LO, HI)

    def snapshot(self):
        """The 'state' message sent to every GUI client 20 times a second."""
        with self.lock:
            q_meas, q_target, q_cmd = self.q_meas.copy(), self.q_target.copy(), self.q_cmd.copy()
        # FK of the measured pose (the solid arm in the 3D view) and of the target
        # (the transparent copy). Only the arm joints go into FK, not the gripper.
        frames = arm.fk_all(q_meas[:arm.n])
        xyz, rpy = T_to_pose(frames[-1])     # last frame = tool centre point
        return dict(
            type="state",
            q=q_meas.tolist(), q_target=q_target.tolist(),
            q_cmd=q_cmd.tolist(),       # the smoothed trajectory being sent (isaac/mirror.py --source cmd)
            frames=[f.tolist() for f in frames],
            target_frames=[f.tolist() for f in arm.fk_all(q_target[:arm.n])],
            tcp=dict(xyz=xyz.tolist(), rpy=rpy.tolist()),
            torque=self.torque_on, sim=self.bus.simulated,
            speed=self.speed_scale, status=self.status, error=self.last_error,
        )

    def close(self):
        """Stop the loop and release the bus (the real bus turns torque off on close)."""
        self.running = False
        self.thread.join(timeout=1)
        self.bus.close()


# ---------------------------------------------------------------------------- web app
app = FastAPI()
app.mount("/static", StaticFiles(directory=ROOT / "static"), name="static")
XL = np.array([s["model"] == "XL320" for s in cfg.SERVOS])   # joints driven by XL-320s
ctl: Controller | None = None     # created in main() once the bus is up
show: Show | None = None          # the demo routine (show.py), created with ctl
policy: PolicyMode | None = None  # the trained reach policy, run in the server (policy_mode.py)
ACCESS_CODE: str | None = None   # set in --lan mode; required for non-local clients


@app.get("/")
def index():
    return FileResponse(ROOT / "static" / "index.html")


def gui_config():
    """What the GUI needs: one entry per servo (sliders) plus the link meshes for the 3D view."""
    g = cfg.GRIPPER
    return dict(
        # one slider per servo; `gripper` marks the jaw so the GUI can treat it differently
        joints=[dict(name=s["name"], model=s["model"], id=s["id"], limits=s["limits"],
                     gripper=s is g) for s in cfg.SERVOS],
        n_arm=len(cfg.JOINTS),
        # mesh file stems in static/meshes/; link i's mesh is drawn at joint i's FK frame,
        # the finger at the hand frame * gripper origin * rotation about the gripper axis
        meshes=dict(base=cfg.BASE_MESH, links=[j["mesh"] for j in cfg.JOINTS],
                    gripper=dict(mesh=g["mesh"], origin_xyz=g["origin_xyz"], axis=g["axis"],
                                 open=g["open"], closed=g["closed"])),
        home=cfg.HOME,
    )


@app.get("/api/config")
def config():
    return gui_config()


@app.websocket("/ws")
async def ws(sock: WebSocket):
    """One GUI client: stream state to it and apply the commands it sends."""
    await sock.accept()
    # In --lan mode anyone not on this machine must present the access code.
    # Close code 4401 tells the page to show its access-code box.
    if ACCESS_CODE and sock.client.host not in ("127.0.0.1", "::1"):
        given = sock.query_params.get("code", "")
        if not secrets.compare_digest(given, ACCESS_CODE):   # constant-time comparison
            await sock.close(code=4401)   # page shows the access-code box
            return

    async def pump():
        # push a fresh state 20 times a second, independently of incoming commands
        while True:
            await sock.send_text(json.dumps({**ctl.snapshot(), "show": show.state(), "policy": policy.state()}))
            await asyncio.sleep(0.05)

    task = asyncio.create_task(pump())
    try:
        while True:
            msg = json.loads(await sock.receive_text())
            # IK can take up to a few hundred ms (unreachable targets with restarts);
            # run it in a worker thread so the state stream keeps flowing meanwhile
            reply = await asyncio.to_thread(handle, msg)
            if reply:
                await sock.send_text(json.dumps(reply))
    except WebSocketDisconnect:
        pass
    finally:
        task.cancel()


def handle(msg):
    """Commands from the GUI. Returns an optional reply dict."""
    kind = msg.get("cmd")
    # any command that moves the arm (or Stop / E-STOP / torque) takes over from the show
    if show.running and kind not in ("show", "speed"):
        show.stop()
    # in policy mode the gizmo / typed target move the policy's target; anything else that
    # moves the arm (sliders, Home, Show, Stop, E-STOP, torque) switches the policy off
    if policy.on and kind not in ("policy", "speed", "teleop", "pose"):
        policy.stop()
    try:
        if kind == "policy":
            # {"action": "on"} run the reach policy toward a target | {"action": "off"}
            if msg.get("action") == "off":
                policy.stop(brake=True)
            else:
                try:
                    policy.start()
                except RuntimeError as e:
                    return dict(type="error", msg=str(e))
            return None
        if policy.on and kind in ("teleop", "pose"):
            t = policy.set_target(msg["xyz"])
            if kind == "teleop":
                return dict(type="teleop", ok=True, exact=bool(np.allclose(t, msg["xyz"])),
                            seq=msg.get("seq"), rot_err=None)
            return dict(type="ik", ok=True, info=dict(attempts=1), q=ctl.q_target[:arm.n].tolist())
        if kind == "show":
            # {"action": "play"} the demo routine (show.py) | {"action": "stop"}
            if msg.get("action") == "stop":
                show.stop(brake=True)
            else:
                try:
                    show.start()
                except RuntimeError as e:
                    return dict(type="error", msg=str(e))
        elif kind == "torque":
            ctl.set_torque(bool(msg["on"]))
        elif kind == "estop":
            ctl.set_torque(False)
        elif kind == "stop":
            ctl.stop()
        elif kind == "speed":
            ctl.speed_scale = float(np.clip(msg["value"], 0.05, 1.0))
        elif kind == "joints":
            # joint sliders / Zero button: direct joint-space target
            ctl.set_target(msg["q"])
        elif kind == "reboot":
            # clear latched servo errors (overload etc.) without a restart
            names = ctl.reboot_faulted()
            return dict(type="info", msg=("Rebooted: " + ", ".join(names)) if names
                        else "No servo reports an error")
        elif kind == "home":
            ctl.set_target(cfg.HOME)
        elif kind == "gripper":
            # either {"action": "open"|"close"} or {"value": radians}
            g = cfg.GRIPPER
            value = {"open": g["open"], "close": g["closed"]}.get(msg.get("action"), msg.get("value"))
            ctl.set_gripper(float(value))
        elif kind == "teleop":
            # drag-the-end-effector: fast IK seeded from the current target so the
            # solution stays on the same branch and the arm follows smoothly
            with ctl.lock:
                seed = ctl.q_target[:arm.n].copy()
            T_goal = np.eye(4)
            T_goal[:3, :3] = np.asarray(msg["R"], float)   # gizmo orientation (3x3)
            T_goal[:3, 3] = msg["xyz"]                     # gizmo position (m)
            if msg.get("orientation", True):
                # exact pose if possible, otherwise exact position + closest orientation
                q, ok, info = arm.ik(T_goal, seed, restarts=0, max_iter=60,
                                     pos_tol=5e-4, rot_tol=1e-2)
                exact = ok
                if not ok:
                    q, ok, info = arm.ik_soft(T_goal, seed)
            else:
                # "hold tool orientation" unticked: position only, the wrist may swing
                q, ok, info = arm.ik(T_goal, seed, orientation=False, restarts=0,
                                     max_iter=60, pos_tol=5e-4)
                exact = ok
            if ok:
                ctl.set_target(q)
            # the GUI colours the gizmo from this: yellow exact, blue approximate, red unreachable
            return dict(type="teleop", ok=ok, exact=exact, seq=msg.get("seq"),
                        rot_err=info.get("rot_err"))
        elif kind in ("pose", "jog"):
            with ctl.lock:
                seed = ctl.q_target[:arm.n].copy()
            if kind == "pose":
                # Cartesian target typed into the GUI (metres, radians)
                T_goal = pose_to_T(msg["xyz"], msg["rpy"])
            else:
                # jog relative to the current target TCP; translation in world frame,
                # rotation about the tool's own axes
                T_goal = arm.fk(seed)
                T_goal[:3, 3] += np.asarray(msg.get("dxyz", (0, 0, 0)), float)
                T_goal = T_goal @ pose_to_T((0, 0, 0), msg.get("drpy", (0, 0, 0)))
            orient = bool(msg.get("orientation", True))
            # jogs are small steps from a good seed, so no random restarts are needed;
            # a typed pose may be far away, so allow 8 restarts to find a solution
            q, ok, info = arm.ik(T_goal, seed, orientation=orient,
                                 restarts=0 if kind == "jog" else 8)
            if ok:
                ctl.set_target(q)
            return dict(type="ik", ok=ok, info=info, q=q.tolist())
        else:
            return dict(type="error", msg=f"unknown cmd {kind}")
    except (BusError, KeyError, ValueError) as e:
        # e.g. torque refused, or a malformed message: show it in the GUI
        return dict(type="error", msg=str(e))


def lan_ip():
    """This machine's address on the local network (no packets are sent)."""
    # "Connecting" a UDP socket just picks the outgoing interface; nothing is transmitted.
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "<this-computer's-ip>"
    finally:
        s.close()


def main():
    global ctl, show, policy
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="no hardware")
    ap.add_argument("--port", default=cfg.PORT)
    ap.add_argument("--http-port", type=int, default=8000)
    ap.add_argument("--lan", action="store_true",
                    help="serve on the local network (phones/other laptops); needs an access code")
    ap.add_argument("--code", help="access code for --lan (default: random 6 digits)")
    ap.add_argument("--ble", action="store_true",
                    help="talk to the arm over Bluetooth (XIAO ESP32-S3 bridge) instead of USB")
    ap.add_argument("--ble-name", default="DXL-Arm", help="Bluetooth name of the bridge")
    ap.add_argument("--ble-pin", default=os.environ.get("DXL_BLE_PIN"),
                    help="PIN of the Bluetooth bridge (default: the DXL_BLE_PIN environment variable)")
    ap.add_argument("--bench", action="store_true",
                    help="loose servos on a bench: limits = full servo travel")
    a = ap.parse_args()

    global arm, ACCESS_CODE, LO, HI
    if a.lan:
        ACCESS_CODE = a.code or f"{secrets.randbelow(10**6):06d}"
    if a.bench:
        # Loose servos can't collide with anything, so allow their full travel.
        # Never use this with the arm assembled.
        for j in cfg.SERVOS:
            j["limits"] = (-np.pi, np.pi) if j["model"] == "XM430" else (-np.radians(150), np.radians(150))
        arm = Arm(cfg.JOINTS, cfg.TOOL_XYZ, cfg.TOOL_RPY)
        LO, HI = servo_limits()
        print("BENCH MODE: joint limits = full servo travel. Do not use with the arm assembled.")
        if a.ble:
            print("  (over Bluetooth the OpenRB firmware still clamps to its own joint limits)")

    if a.sim:
        bus = SimBus(cfg.SERVOS)
        bus.q = [float(x) for x in cfg.HOME]      # start the simulated arm at home
    else:
        if a.ble:
            from ble_bus import BleBus           # needs `bleak` (pip install bleak)
            bus = BleBus(cfg.SERVOS, a.ble_name, pin=a.ble_pin)
        else:
            bus = DxlBus(cfg.SERVOS, a.port, cfg.BAUDRATE, cfg.PROTOCOL)
        # every configured servo must answer with the expected model before we start
        bad = {k: v for k, v in bus.ping_all().items() if not v[0]}
        if bad:
            for k, v in bad.items():
                print(f"  {k}: {v[1]}")
            raise SystemExit("Some servos did not respond - check IDs, baud, power.")
        bus.setup()                               # operating mode, speed limits, torque off
    ctl = Controller(bus)
    show = Show(ctl, arm)
    policy = PolicyMode(ctl, arm)
    print(f"Open http://localhost:{a.http_port}  "
          f"({'SIM' if a.sim else 'Bluetooth ' + a.ble_name if a.ble else a.port})")
    if a.lan:
        print(f"On other devices (same WiFi): http://{lan_ip()}:{a.http_port}")
        print(f"Access code: {ACCESS_CODE}")
    try:
        try:
            uvicorn = importlib.import_module("uvicorn")
        except ModuleNotFoundError as e:
            if e.name == "uvicorn":
                raise SystemExit("The web server requires uvicorn. Install it with: pip install uvicorn") from e
            raise
        # 127.0.0.1 = this laptop only; 0.0.0.0 = every network interface (--lan)
        uvicorn.run(app, host="0.0.0.0" if a.lan else "127.0.0.1", port=a.http_port,
                    log_level="warning")
    finally:
        ctl.close()                               # always release the servos on exit


if __name__ == "__main__":
    main()

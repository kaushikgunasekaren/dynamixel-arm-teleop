"""
Local web server: browser GUI <-> WebSocket <-> kinematics <-> Dynamixel bus.

Run:  .venv/bin/python server.py          (real robot on robot_config.PORT)
      .venv/bin/python server.py --sim    (no hardware)
Then open http://localhost:8000
"""
from __future__ import annotations

import argparse
import asyncio
import importlib
import json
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
from dxl_bus import DxlBus, SimBus, BusError
from kinematics import Arm, pose_to_T, T_to_pose

ROOT = Path(__file__).parent
arm = Arm(cfg.JOINTS, cfg.TOOL_XYZ, cfg.TOOL_RPY)


class Controller:
    """Owns the bus. A background thread streams interpolated goals at CONTROL_HZ."""

    def __init__(self, bus):
        self.bus = bus
        self.lock = threading.Lock()       # protects state
        self.bus_lock = threading.Lock()   # serialises serial-port access
        self.q_meas = np.array(bus.read_positions())
        self.q_cmd = self.q_meas.copy()      # what we are sending right now
        self.q_target = self.q_meas.copy()   # where we are heading
        self.torque_on = False
        self.speed_scale = 0.5
        self.status = bus.read_status()
        self.last_error = ""
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        dt = 1.0 / cfg.CONTROL_HZ
        n = 0
        while self.running:
            t0 = time.monotonic()
            try:
                with self.bus_lock:
                    q = np.array(self.bus.read_positions())
                with self.lock:
                    self.q_meas = q
                    if self.torque_on:
                        step = cfg.MAX_JOINT_SPEED * self.speed_scale * dt
                        self.q_cmd += np.clip(self.q_target - self.q_cmd, -step, step)
                        goal = self.q_cmd.copy()
                    else:
                        # follow the arm when limp so enabling torque doesn't jump
                        self.q_cmd = q.copy()
                        self.q_target = q.copy()
                        goal = None
                with self.bus_lock:
                    if goal is not None:
                        self.bus.write_goals(goal)
                    if n % cfg.CONTROL_HZ == 0:  # ~1 Hz diagnostics
                        self.status = self.bus.read_status()
                self.last_error = ""
            except BusError as e:
                self.last_error = str(e)
            n += 1
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

    # ---- commands
    def set_torque(self, on):
        if not on:  # E-stop path: no reads, just cut torque on every servo
            with self.bus_lock, self.lock:
                self.torque_on = False
                self.bus.torque(False)
            return
        with self.bus_lock, self.lock:
            q = np.array(self.bus.read_positions())
            if on:
                bad = [f"{arm.names[i]} at {np.degrees(q[i]):.0f}°" for i in range(arm.n)
                       if not arm.lo[i] - 1e-3 <= q[i] <= arm.hi[i] + 1e-3]
                if bad:
                    raise BusError("Torque refused, outside joint limits (calibrate robot_config.py "
                                   "or move by hand): " + ", ".join(bad))
            self.q_meas, self.q_cmd, self.q_target = q, q.copy(), q.copy()
            self.bus.torque(on)
            self.torque_on = on

    def set_target(self, q):
        q = np.clip(np.asarray(q, float), arm.lo, arm.hi)
        with self.lock:
            self.q_target = q
        return q

    def stop(self):
        with self.lock:
            self.q_target = self.q_cmd.copy()

    def snapshot(self):
        with self.lock:
            q_meas, q_target = self.q_meas.copy(), self.q_target.copy()
        frames = arm.fk_all(q_meas)
        xyz, rpy = T_to_pose(frames[-1])
        return dict(
            type="state",
            q=q_meas.tolist(), q_target=q_target.tolist(),
            frames=[f.tolist() for f in frames],
            target_frames=[f.tolist() for f in arm.fk_all(q_target)],
            tcp=dict(xyz=xyz.tolist(), rpy=rpy.tolist()),
            torque=self.torque_on, sim=self.bus.simulated,
            speed=self.speed_scale, status=self.status, error=self.last_error,
        )

    def close(self):
        self.running = False
        self.thread.join(timeout=1)
        self.bus.close()


app = FastAPI()
app.mount("/static", StaticFiles(directory=ROOT / "static"), name="static")
ctl: Controller | None = None
ACCESS_CODE: str | None = None   # set in --lan mode; required for non-local clients


@app.get("/")
def index():
    return FileResponse(ROOT / "static" / "index.html")


@app.get("/api/config")
def config():
    return dict(
        joints=[dict(name=j["name"], model=j["model"], id=j["id"], limits=j["limits"],
                     axis=j["axis"]) for j in cfg.JOINTS],
        home=cfg.HOME,
    )


@app.websocket("/ws")
async def ws(sock: WebSocket):
    await sock.accept()
    if ACCESS_CODE and sock.client.host not in ("127.0.0.1", "::1"):
        given = sock.query_params.get("code", "")
        if not secrets.compare_digest(given, ACCESS_CODE):
            await sock.close(code=4401)   # page shows the access-code box
            return

    async def pump():
        while True:
            await sock.send_text(json.dumps(ctl.snapshot()))
            await asyncio.sleep(0.05)

    task = asyncio.create_task(pump())
    try:
        while True:
            msg = json.loads(await sock.receive_text())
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
    try:
        if kind == "torque":
            ctl.set_torque(bool(msg["on"]))
        elif kind == "estop":
            ctl.set_torque(False)
        elif kind == "stop":
            ctl.stop()
        elif kind == "speed":
            ctl.speed_scale = float(np.clip(msg["value"], 0.05, 1.0))
        elif kind == "joints":
            ctl.set_target(msg["q"])
        elif kind == "home":
            ctl.set_target(cfg.HOME)
        elif kind == "teleop":
            # drag-the-end-effector: fast IK seeded from the current target so the
            # solution stays on the same branch and the arm follows smoothly
            with ctl.lock:
                seed = ctl.q_target.copy()
            T_goal = np.eye(4)
            T_goal[:3, :3] = np.asarray(msg["R"], float)
            T_goal[:3, 3] = msg["xyz"]
            if msg.get("orientation", True):
                # exact pose if possible, otherwise exact position + closest orientation
                q, ok, info = arm.ik(T_goal, seed, restarts=0, max_iter=60,
                                     pos_tol=5e-4, rot_tol=1e-2)
                exact = ok
                if not ok:
                    q, ok, info = arm.ik_soft(T_goal, seed)
            else:
                q, ok, info = arm.ik(T_goal, seed, orientation=False, restarts=0,
                                     max_iter=60, pos_tol=5e-4)
                exact = ok
            if ok:
                ctl.set_target(q)
            return dict(type="teleop", ok=ok, exact=exact, seq=msg.get("seq"),
                        rot_err=info.get("rot_err"))
        elif kind in ("pose", "jog"):
            with ctl.lock:
                seed = ctl.q_target.copy()
            if kind == "pose":
                T_goal = pose_to_T(msg["xyz"], msg["rpy"])
            else:
                # jog relative to the current target TCP; translation in world frame,
                # rotation about the tool's own axes
                T_goal = arm.fk(seed)
                T_goal[:3, 3] += np.asarray(msg.get("dxyz", (0, 0, 0)), float)
                T_goal = T_goal @ pose_to_T((0, 0, 0), msg.get("drpy", (0, 0, 0)))
            orient = bool(msg.get("orientation", True))
            q, ok, info = arm.ik(T_goal, seed, orientation=orient,
                                 restarts=0 if kind == "jog" else 8)
            if ok:
                ctl.set_target(q)
            return dict(type="ik", ok=ok, info=info, q=q.tolist())
        else:
            return dict(type="error", msg=f"unknown cmd {kind}")
    except (BusError, KeyError, ValueError) as e:
        return dict(type="error", msg=str(e))


def lan_ip():
    """This machine's address on the local network (no packets are sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "<this-computer's-ip>"
    finally:
        s.close()


def main():
    global ctl
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="no hardware")
    ap.add_argument("--port", default=cfg.PORT)
    ap.add_argument("--http-port", type=int, default=8000)
    ap.add_argument("--lan", action="store_true",
                    help="serve on the local network (phones/other laptops); needs an access code")
    ap.add_argument("--code", help="access code for --lan (default: random 6 digits)")
    ap.add_argument("--bench", action="store_true",
                    help="loose servos on a bench: limits = full servo travel")
    a = ap.parse_args()

    global arm, ACCESS_CODE
    if a.lan:
        ACCESS_CODE = a.code or f"{secrets.randbelow(10**6):06d}"
    if a.bench:
        for j in cfg.JOINTS:
            j["limits"] = (-np.pi, np.pi) if j["model"] == "XM430" else (-np.radians(150), np.radians(150))
        arm = Arm(cfg.JOINTS, cfg.TOOL_XYZ, cfg.TOOL_RPY)
        print("BENCH MODE: joint limits = full servo travel. Do not use with the arm assembled.")

    if a.sim:
        bus = SimBus(cfg.JOINTS)
        bus.q = list(cfg.HOME)
    else:
        bus = DxlBus(cfg.JOINTS, a.port, cfg.BAUDRATE, cfg.PROTOCOL)
        bad = {k: v for k, v in bus.ping_all().items() if not v[0]}
        if bad:
            for k, v in bad.items():
                print(f"  {k}: {v[1]}")
            raise SystemExit("Some servos did not respond - check IDs, baud, power.")
        bus.setup()
    ctl = Controller(bus)
    print(f"Open http://localhost:{a.http_port}  ({'SIM' if a.sim else a.port})")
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
        uvicorn.run(app, host="0.0.0.0" if a.lan else "127.0.0.1", port=a.http_port,
                    log_level="warning")
    finally:
        ctl.close()


if __name__ == "__main__":
    main()

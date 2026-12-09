"""The demo "show": a ~2 min choreographed routine the server plays on the arm.

Started from the GUI's "Play show" button (cmd "show"). It runs on whatever the server
drives - the real arm or the simulator - so the phone GUI and the Isaac Sim mirror
(isaac/mirror.py) both follow it live. When it ends (or any other GUI command, Stop or
E-STOP interrupts it) the arm stays where it is and the GUI has full control again.

The routine is built from ordinary joint targets fed to the controller one after another,
so it obeys the same limits, speed ramps and joint synchronisation as the GUI. Every
waypoint, and the straight joint-space path into it, is checked against the joint limits
and a minimum height above the table when the server starts (validate()): see
tests/test_show.py.
"""
from __future__ import annotations

import threading
import time

import numpy as np

import robot_config as cfg

DEG = np.pi / 180
GRIP_OPEN, GRIP_CLOSED = cfg.GRIPPER["open"], cfg.GRIPPER["closed"]
TABLE_Z = 0.0             # base frame origin = the base plate's underside, on the table (J1 is 43 mm up)
MIN_TOOL_Z = TABLE_Z + 0.010   # keep the tool tip (fingertips) 10 mm above the table
BLOCK = 0.025             # the 25 mm block on the pick pad (Isaac mirror; or a real one)
GRASP_Z = TABLE_Z + 0.015 # fingertips 15 mm up: the jaws close on the block's upper half
MIN_ELBOW_Z = TABLE_Z + 0.06   # ...and every other joint 60 mm above it
SHOW_SPEED = 0.6          # fraction of MAX_JOINT_SPEED the show runs at (the real arm too)


def J(j1, j2, j3, j4, j5, grip=None):
    """A joint waypoint in degrees; grip None = keep the gripper where it is."""
    return dict(q=np.array([j1, j2, j3, j4, j5]) * DEG, grip=grip)


# Tool orientations the 5-joint arm reaches with the forearm untwisted (J4 = 0), facing the
# front (-Y); aim() turns them towards the target. DOWN: J2 + J3 - J5 = 180 deg (tool points
# at the table); FORWARD: = 90 deg (tool points straight ahead).
POSE_DOWN = np.array([0, 45, 100, 0, -35]) * DEG
POSE_FORWARD = np.array([0, 30, 60, 0, 0]) * DEG


def aim(arm, xyz, seed, pose=POSE_DOWN):
    """IK: tool tip at xyz (m, base frame) with the tool held like `pose`, turned about the
    base axis to face xyz (ik_soft: position first, closest orientation)."""
    xyz = np.asarray(xyz, float)
    yaw = np.arctan2(xyz[0], -xyz[1])          # J1 > 0 turns the arm towards +X
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ arm.fk(pose)[:3, :3]
    T[:3, 3] = xyz
    q, ok, info = arm.ik_soft(T, seed, max_iter=300)
    if np.linalg.norm(arm.fk(q)[:3, 3] - xyz) > 2e-3:     # within 2 mm
        raise ValueError(f"show: pose {np.round(xyz, 3)} unreachable ({info})")
    return q


def build(arm):
    """The routine: a list of (title, [steps]). A step is a waypoint dict from J() plus
    optional 'dwell' (s to wait after arriving) and 'speed' (multiplier), or a 'path':
    a list of arm poses streamed at 'rate' Hz (smooth curves such as the circle)."""
    home = np.array(cfg.HOME[:arm.n])
    acts = []

    # 1. wake up: stand up straight, look left and right, nod
    acts.append(("Waking up", [
        J(0, 0, 0, 0, 0, GRIP_CLOSED),
        dict(J(60, 10, 25, 0, -30), dwell=0.2),
        dict(J(-60, 10, 25, 0, -30), dwell=0.2),
        J(0, 10, 25, 0, -30),
        dict(J(0, 10, 25, 0, 30), speed=1.3),
        dict(J(0, 10, 25, 0, -30), speed=1.3),
        J(0, 0, 0, 0, 0),
    ]))

    # 2. wave hello: arm leaning towards the audience (the front, -Y), the wrist waves
    wave = [J(0, 15, 30, 0, 0, GRIP_OPEN)]
    for _ in range(3):
        wave += [dict(J(0, 15, 30, 0, 40), speed=1.5), dict(J(0, 15, 30, 0, -40), speed=1.5)]
    wave += [J(0, 15, 30, 0, 0, GRIP_CLOSED), dict(J(0, 15, 30, 0, 0, GRIP_OPEN), dwell=0.3)]
    acts.append(("Waving hello", wave))

    # 3. pick and place the 25 mm block: tool pointing down, pick at the right, place at the left
    # (the arm's front is -Y: HOME reaches out to y = -0.3 m)
    pick, place = np.array([0.15, -0.22]), np.array([-0.15, -0.22])
    seed = POSE_DOWN.copy()
    steps = []
    for xy, grip_after in ((pick, GRIP_CLOSED), (place, GRIP_OPEN)):
        above = aim(arm, [*xy, 0.10], seed)
        low = aim(arm, [*xy, GRASP_Z], above)
        steps += [dict(q=above, grip=None),
                  dict(q=low, grip=None, speed=0.6, dwell=0.2),
                  dict(q=low, grip=grip_after, dwell=0.5),
                  dict(q=above, grip=None, speed=0.8)]
        seed = above
    steps[0]["grip"] = GRIP_OPEN
    acts.append(("Pick and place", steps))

    # 4. draw a circle in the air: upright, facing the audience, tool pointing forward
    centre, r = np.array([0.0, -0.30, 0.25]), 0.05          # x, y, z (m)
    pt = lambda a: centre + r * np.array([np.cos(a), 0.0, np.sin(a)])
    path, seed = [], aim(arm, pt(0.0), POSE_FORWARD, POSE_FORWARD)
    for a in np.linspace(0, 2 * np.pi, 73):
        seed = aim(arm, pt(a), seed, POSE_FORWARD)
        path.append(seed)
    acts.append(("Drawing a circle", [dict(q=path[0], grip=GRIP_CLOSED, dwell=0.2),
                                      dict(path=path, rate=12)]))

    # 5. multi-axis flourishes
    # a) figure eight in the air, facing the audience (IK along the curve)
    c8, w8, h8 = np.array([0.0, -0.30, 0.25]), 0.05, 0.03
    p8 = lambda t: c8 + np.array([w8 * np.sin(t), 0.0, h8 * np.sin(2 * t)])
    eight, seed = [], aim(arm, p8(0.0), POSE_FORWARD, POSE_FORWARD)
    for t in np.linspace(0, 2 * np.pi, 97):
        seed = aim(arm, p8(t), seed, POSE_FORWARD)
        eight.append(seed)
    acts.append(("Figure eight", [dict(q=eight[0], dwell=0.2), dict(path=eight, rate=12)]))

    # b) rising spiral: tool pointing down, two turns climbing 10 cm over the mat
    cs, rs = np.array([0.0, -0.27]), 0.045
    ps = lambda t: np.array([cs[0] + rs * np.cos(t), cs[1] + rs * np.sin(t), 0.08 + 0.10 * t / (4 * np.pi)])
    spiral, seed = [], aim(arm, ps(0.0), POSE_DOWN, POSE_DOWN)
    for t in np.linspace(0, 4 * np.pi, 121):
        seed = aim(arm, ps(t), seed, POSE_DOWN)
        spiral.append(seed)
    acts.append(("Rising spiral", [dict(q=spiral[0], dwell=0.2), dict(path=spiral, rate=12)]))

    # c) dance: every joint on its own sine wave (different amplitudes, frequencies and
    # phases), faded in and out so it starts and ends at rest at the base pose
    base, rate, dur = np.array([0, 20, 40, 0, 10]) * DEG, 20, 13.0
    amp = np.array([35, 12, 15, 34, 20]) * DEG
    mult = np.array([1, 2, 2, 1, 2])                          # frequency multiples
    phase = np.array([0, 0, np.pi / 2, np.pi / 2, np.pi])
    w = 0.7                                                   # rad/s: peak joint speed <= ~28 deg/s
    dance = []
    for t in np.arange(0, dur, 1.0 / rate):
        env = min(1.0, t / 2.0, (dur - t) / 2.0)              # 2 s fade in / out
        env = env * env * (3 - 2 * env)                       # smoothstep
        dance.append(base + env * amp * np.sin(mult * w * t + phase) - env * amp * np.sin(phase))
    acts.append(("Dancing", [dict(q=base, grip=GRIP_OPEN, dwell=0.2), dict(path=dance, rate=rate),
                             dict(q=base, dwell=0.2)]))

    # 5. forearm twirl and a bow, then home
    acts.append(("Twirl and bow", [
        J(0, 0, 30, 0, 30),
        dict(J(0, 0, 30, -140, 30, GRIP_OPEN), speed=1.4),
        dict(J(0, 0, 30, 140, 30, GRIP_CLOSED), speed=1.4),
        J(0, 0, 30, 0, 30, GRIP_OPEN),
        dict(J(0, 55, 50, 0, 70), dwell=0.6),
        dict(q=home, grip=cfg.HOME[arm.n]),
    ]))
    return acts


def flatten(acts):
    """[(title, step), ...] in play order; paths expanded to their poses for checks."""
    return [(title, s) for title, steps in acts for s in steps]


def validate(arm, acts, start=None):
    """Raise ValueError if any waypoint, or the joint-space path into it, leaves the joint
    limits or dips the tool / a joint too close to the table."""
    lo = np.array([s["limits"][0] for s in cfg.SERVOS])
    hi = np.array([s["limits"][1] for s in cfg.SERVOS])
    prev = np.array(cfg.HOME[:arm.n]) if start is None else np.asarray(start, float)
    for title, s in flatten(acts):
        poses = s["path"] if "path" in s else [s["q"]]
        for q in poses:
            q = np.asarray(q, float)
            if np.any(q < lo[:arm.n] - 1e-6) or np.any(q > hi[:arm.n] + 1e-6):
                raise ValueError(f"show '{title}': {np.round(q / DEG, 1)} outside the joint limits")
            for u in np.linspace(0, 1, 15):               # straight joint-space move into it
                frames = arm.fk_all(prev + u * (q - prev))
                z = np.array([f[2, 3] for f in frames])
                if z[-1] < MIN_TOOL_Z or np.any(z[2:-1] < MIN_ELBOW_Z):
                    raise ValueError(f"show '{title}': {np.round(q / DEG, 1)} goes too close "
                                     f"to the table (z {np.round(z * 1000)} mm)")
            prev = q
        g = s.get("grip")
        if g is not None and not cfg.GRIPPER["limits"][0] <= g <= cfg.GRIPPER["limits"][1]:
            raise ValueError(f"show '{title}': gripper {g / DEG:.0f} deg outside its limits")


class Show:
    """Plays build(arm) on a Controller in a background thread."""

    def __init__(self, ctl, arm):
        self.ctl, self.arm = ctl, arm
        self.acts = build(arm)
        validate(arm, self.acts)
        self.thread = None
        self.cancel = threading.Event()
        self.brake = False
        self.title = ""            # the act being played (GUI status)
        self.progress = 0.0        # 0..1

    @property
    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self):
        if self.running:
            return
        if not self.ctl.torque_on:
            raise RuntimeError("Enable torque first")
        self.cancel.clear()
        self.thread = threading.Thread(target=self._play, daemon=True)
        self.thread.start()

    def stop(self, brake=False):
        """End the show. brake=True ("Stop show"): the arm brakes where it is. Otherwise
        another command is taking over and sets its own target once this returns."""
        self.brake = brake
        self.cancel.set()
        if self.running and threading.current_thread() is not self.thread:
            self.thread.join(timeout=1.0)        # no show targets after this returns

    def state(self):
        return dict(running=self.running, title=self.title, progress=round(self.progress, 3))

    # ---- playback
    def _arrived(self, tol=0.6 * DEG):
        """The trajectory has reached the controller's CURRENT target. (Not the target this
        step asked for: the gripper's stall guard re-aims the gripper at the object it closed
        on, and waiting for the original "closed" angle stalled the show on a real block.)"""
        with self.ctl.lock:
            return (np.all(np.abs(self.ctl.q_cmd - self.ctl.q_target) < tol)
                    and np.all(np.abs(self.ctl.v_cmd) < 2 * DEG))

    def _go(self, q, grip, speed, timeout=15.0):
        """Aim at q (+ gripper) and wait until the trajectory gets there (or cancel)."""
        n = self.arm.n
        with self.ctl.lock:
            full = self.ctl.q_target.copy()
        full[:n] = q
        if grip is not None:
            full[n] = grip
        self.ctl.speed_scale = SHOW_SPEED * speed
        self.ctl.set_target(full)
        t0 = time.monotonic()
        while not self._arrived():
            if self.cancel.wait(0.02) or not self.ctl.torque_on:
                return False                      # interrupted: end the show
            if time.monotonic() - t0 > timeout:
                print(f"show: step timed out after {timeout:.0f} s, moving on")
                return True                       # stuck (e.g. blocked): skip ahead, don't quit
        return True

    def _play(self):
        saved_speed = self.ctl.speed_scale
        steps = flatten(self.acts)
        try:
            for k, (title, s) in enumerate(steps):
                self.title, self.progress = title, k / len(steps)
                if self.cancel.is_set() or not self.ctl.torque_on:
                    break
                if "path" in s:
                    self.ctl.speed_scale = SHOW_SPEED
                    for q in s["path"]:
                        self.ctl.set_target(q)
                        if self.cancel.wait(1.0 / s["rate"]) or not self.ctl.torque_on:
                            break
                    continue
                if not self._go(s["q"], s.get("grip"), s.get("speed", 1.0)):
                    break
                if s.get("dwell") and self.cancel.wait(s["dwell"]):
                    break
        finally:
            self.ctl.speed_scale = saved_speed
            if self.cancel.is_set() and self.brake:
                self.ctl.stop()                         # "Stop show": brake where it is
            self.title, self.progress = "", 0.0

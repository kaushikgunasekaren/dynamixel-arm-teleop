"""Policy mode: the reach policy trained in Isaac Lab, run inside server.py (GUI "Policy" button).

While it is on, the policy drives the arm toward a target point at 30 Hz, exactly as
isaac/run_policy.py does from outside (same observation, same NumPy network, unfiltered:
the setting that held best on the real arm). The GUI's drag gizmo and typed Cartesian target
then set the policy's TARGET instead of running IK. Targets are clamped to the box the policy
was trained on. Any other motion command (sliders, Home, Show, Stop, E-STOP, torque off)
switches it off. The weights are reloaded each time it is switched on, so a newly exported
model/reach_policy.npz is picked up without restarting the server.
"""
from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

import numpy as np

import robot_config as cfg

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "isaac"))
from run_policy import ACTION_SCALE, N_ARM, POLICY_HZ, POLICY_ZERO, Policy  # noqa: E402

POLICY_PATH = ROOT / "model" / "reach_policy.npz"
# the training target box (isaac/dxl_reach.py TARGET_X/Y/Z), base frame, metres
BOX_LO = np.array([-0.10, -0.40, 0.08])
BOX_HI = np.array([0.10, -0.30, 0.24])


class PolicyMode:
    def __init__(self, ctl, arm):
        self.ctl, self.arm = ctl, arm
        self.thread = None
        self.stop_evt = threading.Event()
        self.target = None
        self.lock = threading.Lock()
        self.brake = False

    @property
    def on(self):
        return self.thread is not None and self.thread.is_alive()

    def available(self):
        return POLICY_PATH.exists()

    def start(self):
        if self.on:
            return
        if not self.ctl.torque_on:
            raise RuntimeError("Enable torque first")
        if not self.available():
            raise RuntimeError(f"No policy at {POLICY_PATH.name}")
        policy = Policy(POLICY_PATH)
        # first target: where the tool is now, pulled into the training box
        with self.ctl.lock:
            q = self.ctl.q_meas.copy()
        self.set_target(self.arm.fk(q[:self.arm.n])[:3, 3])
        self.stop_evt.clear()
        self.thread = threading.Thread(target=self._run, args=(policy,), daemon=True)
        self.thread.start()

    def stop(self, brake=False):
        """brake=True (the GUI's Policy button): the arm brakes where it is. Otherwise another
        command is taking over and sets its own target once this returns."""
        self.brake = brake
        self.stop_evt.set()
        if self.on and threading.current_thread() is not self.thread:
            self.thread.join(timeout=1.0)

    def set_target(self, xyz):
        """Returns the target actually used (clamped to the training box)."""
        t = np.clip(np.asarray(xyz, float), BOX_LO, BOX_HI)
        with self.lock:
            self.target = t
        return t

    def state(self):
        with self.lock:
            t = None if self.target is None else self.target.tolist()
        return dict(on=self.on, available=self.available(), target=t)

    def _run(self, policy):
        quat = np.array([0, 0, 0, 1], dtype=np.float32)       # orientation unused (identity, xyzw)
        last_action = np.zeros(N_ARM, dtype=np.float32)
        q_prev = t_prev = None
        dt = 1.0 / POLICY_HZ
        try:
            while not self.stop_evt.is_set() and self.ctl.torque_on:
                t0 = time.monotonic()
                with self.ctl.lock:
                    q = (self.ctl.q_meas - POLICY_ZERO).astype(np.float32)
                qd = np.zeros_like(q) if q_prev is None else (q - q_prev) / max(t0 - t_prev, 1e-3)
                q_prev, t_prev = q, t0
                with self.lock:
                    target = self.target.astype(np.float32)
                obs = np.concatenate([q, qd, target, quat, last_action]).astype(np.float32)
                action = policy(obs)[:N_ARM].astype(np.float32)
                last_action = action
                self.ctl.set_target(ACTION_SCALE * action + POLICY_ZERO[:N_ARM])
                self.stop_evt.wait(max(0.0, dt - (time.monotonic() - t0)))
        finally:
            if self.brake and self.ctl.torque_on:
                self.ctl.stop()                                # switched off: hold where it is

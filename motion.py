"""
Motion smoothing: an acceleration-limited ("trapezoidal") joint trajectory.

The control loop calls smooth_step() every tick. Each joint speeds up at most
`amax`, cruises at most `vmax`, and starts braking early enough to stop exactly on
its target, so every move starts and ends gently instead of with a jolt. When the
target keeps moving (dragging the teleop gizmo), the joints follow it with the same
limits, which also filters out the small jumps of a hand-held drag.

static/sim.js has a JavaScript copy (smoothStep) for the in-browser twin and the
Bluetooth path; tests/test_sim_js.py checks that the two agree.
"""
import numpy as np


def smooth_step(q, v, target, vmax, amax, dt):
    """
    One control tick. q, v, target: joint positions (rad), velocities (rad/s) and goals.
    vmax (rad/s) and amax (rad/s^2) are the limits; dt the tick length (s).
    Returns the new (q, v).
    """
    q = np.asarray(q, float)
    v = np.asarray(v, float)
    e = np.asarray(target, float) - q
    # The fastest speed from which we can still brake to a stop exactly at the target.
    # In discrete ticks, braking from v = k*u (u = amax*dt, the most speed lost per tick)
    # covers dt*u*(k + (k-1) + ... + 1) = dt*u*k(k+1)/2, so solve that for k. (The continuous
    # formula v^2 = 2 a d overshoots by about one tick's travel.)
    u = amax * dt
    v_brake = u * (np.sqrt(1.0 + 8.0 * np.abs(e) / (u * dt)) - 1.0) / 2.0
    v_want = np.sign(e) * np.minimum(np.minimum(vmax, v_brake), np.abs(e) / dt)
    # change speed by at most amax * dt per tick: this is the smoothing
    v = v + np.clip(v_want - v, -amax * dt, amax * dt)
    q = q + v * dt
    # arrived and nearly still: land exactly on the target (no creeping, no dither)
    done = (np.abs(np.asarray(target) - q) < 1e-4) & (np.abs(v) <= amax * dt)
    q = np.where(done, target, q)
    v = np.where(done, 0.0, v)
    return q, v


def stopping_point(q, v, amax, dt):
    """Where each joint comes to rest if it brakes as hard as allowed from (q, v) now."""
    q = np.asarray(q, float)
    v = np.asarray(v, float)
    # the discrete braking distance from smooth_step: v^2/(2a) plus half a tick's travel
    return q + np.sign(v) * (v * v / (2.0 * amax) + np.abs(v) * dt / 2.0)

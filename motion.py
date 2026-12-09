"""
Motion smoothing: an acceleration-limited ("trapezoidal") joint trajectory.

The control loop calls smooth_step() every tick. Each joint speeds up at most
`amax`, cruises at most `vmax`, and starts braking early enough to stop exactly on
its target, so every move starts and ends gently instead of with a jolt. When the
target keeps moving (dragging the teleop gizmo), the joints follow it with the same
limits, which also filters out the small jumps of a hand-held drag.

Joint synchronisation (sync_limits): on its own, each joint ramps independently, so in a
multi-joint move the short moves finish first. sync_limits() scales each joint's speed and
acceleration limits by its share of the largest remaining move, so every joint follows a
scaled copy of the slowest joint's profile: all start and arrive together and the arm moves
in a straight line in joint space, with no move taking longer than before.

static/sim.js has a JavaScript copy (smoothStep, syncLimits) for the in-browser twin and the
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
    # (u = 0 for a joint sync_limits has nothing left to move: no braking speed, stays put)
    u_safe = np.where(u > 0, u, 1.0)
    v_brake = np.where(u > 0, u_safe * (np.sqrt(1.0 + 8.0 * np.abs(e) / (u_safe * dt)) - 1.0) / 2.0, 0.0)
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


def sync_limits(q, v, target, vmax, amax, n=None, min_share=None):
    """
    Per-joint (vmax, amax) arrays that make joints [0, n) start and finish a move together
    (joints from n on, e.g. the gripper, keep the plain limits and move on their own).

    Each joint's limits are scaled by |its remaining distance| / |the largest one|. In
    smooth_step the braking speed then scales by the same factor, so for a move from rest
    every joint's trajectory is the leading joint's, shrunk to its own distance. Recomputed
    every tick, so a target that keeps moving (teleop, the policy) stays smooth: the limits
    only ever go down from the global ones. A joint still moving from an earlier target keeps
    at least the deceleration it needs to stop within its remaining distance (no overshoot).

    min_share (per joint, 0..1, optional): never scale a joint's limits below this fraction.
    Used for the XL-320s: stretched into a crawl of a few deg/s they step tick by tick
    (0.29 deg) and jitter; with a floor they move briskly and simply arrive a little early.
    """
    q = np.asarray(q, float)
    v = np.asarray(v, float)
    n = len(q) if n is None else n
    vm = np.broadcast_to(np.asarray(vmax, float), (len(q),)).copy()   # scalar or per joint
    am = np.broadcast_to(np.asarray(amax, float), (len(q),)).copy()
    a0 = am.copy()                       # the unscaled acceleration limits
    e = np.abs(np.asarray(target, float)[:n] - q[:n])
    emax = e.max() if n else 0.0
    if emax < 1e-6:                      # nothing (left) to synchronise
        return vm, am
    s = e / emax
    if min_share is not None:
        s = np.minimum(np.maximum(s, np.asarray(min_share, float)[:n]), 1.0)
    vm[:n] *= s
    am[:n] *= s
    # A joint moving faster than its share of the leading joint's speed (the target jumped
    # mid-move), or away from its target, may not be able to stop in time on scaled-down
    # limits: give it the deceleration it needs (v^2 / 2e), up to the global limit. Joints
    # already moving in proportion don't need this and keep exactly the scaled profile.
    vn, err = v[:n], np.asarray(target, float)[:n] - q[:n]
    lead_speed = abs(vn[np.argmax(e)])
    away = vn * err < 0
    fast = np.abs(vn) > s * lead_speed + 1e-9
    need = vn ** 2 / (2.0 * np.maximum(e, 1e-9))
    am[:n] = np.where(away, a0[:n], np.where(fast, np.minimum(np.maximum(am[:n], need), a0[:n]), am[:n]))
    return vm, am


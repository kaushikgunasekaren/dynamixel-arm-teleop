"""The acceleration-limited trajectory in motion.py (motion smoothing)."""
import numpy as np

from motion import smooth_step, stopping_point

DT = 0.02
VMAX, AMAX = 1.0, 3.0
# Braking lands within a fraction of a tick's speed step of the goal; 2e-4 rad (0.01 deg) is
# a tenth of the finest servo step (XM430: 0.088 deg), so it cannot show on the arm.
OVERSHOOT = 2e-4


def run(q0, target, n=400, v0=None):
    q, v = np.array(q0, float), np.zeros(len(q0)) if v0 is None else np.array(v0, float)
    qs, vs = [q.copy()], [v.copy()]
    for _ in range(n):
        q, v = smooth_step(q, v, target, VMAX, AMAX, DT)
        qs.append(q.copy()); vs.append(v.copy())
    return np.array(qs), np.array(vs)


def test_reaches_target_exactly_without_overshoot():
    qs, vs = run([0.0, 0.0, 1.0], [1.0, -0.3, 1.0])
    assert np.allclose(qs[-1], [1.0, -0.3, 1.0]) and np.allclose(vs[-1], 0)
    assert qs[:, 0].max() <= 1.0 + OVERSHOOT and qs[:, 1].min() >= -0.3 - OVERSHOOT   # not past the goal
    assert np.all(qs[:, 2] == 1.0)                                             # a joint at its goal stays put


def test_speed_and_acceleration_stay_within_limits():
    qs, vs = run([0.0], [2.0])
    assert np.abs(vs).max() <= VMAX + 1e-9
    assert np.abs(np.diff(vs[:, 0])).max() <= AMAX * DT + 1e-9
    # it really ramps: the first tick moves only a little, not at full speed
    assert vs[1, 0] == AMAX * DT


def test_reversing_target_brakes_smoothly():
    qs, vs = run([0.0], [2.0], n=30)                    # moving at speed
    q, v = qs[-1], vs[-1]
    qs2, vs2 = run(q, [0.0], v0=v)                      # target jumps behind it
    assert np.abs(np.diff(np.concatenate([vs[:, 0], vs2[1:, 0]]))).max() <= AMAX * DT + 1e-9
    assert np.allclose(qs2[-1], 0.0)


def test_stopping_point_is_where_it_comes_to_rest():
    qs, vs = run([0.0], [2.0], n=30)
    q, v = qs[-1], vs[-1]
    stop = stopping_point(q, v, AMAX, DT)
    qs2, _ = run(q, stop, v0=v)
    assert np.allclose(qs2[-1], stop)
    assert qs2[:, 0].max() <= stop[0] + OVERSHOOT       # no overshoot while stopping


# ---- joint synchronisation (sync_limits)
from motion import sync_limits  # noqa: E402


def run_sync(q0, target, n_sync, n=600, v0=None):
    """Like run(), but with the per-joint limits from sync_limits every tick."""
    q, v = np.array(q0, float), np.zeros(len(q0)) if v0 is None else np.array(v0, float)
    qs, vs = [q.copy()], [v.copy()]
    for _ in range(n):
        vm, am = sync_limits(q, v, target, VMAX, AMAX, n=n_sync)
        q, v = smooth_step(q, v, target, vm, am, DT)
        qs.append(q.copy()); vs.append(v.copy())
    return np.array(qs), np.array(vs)


def arrival_tick(qs, target, j):
    return int(np.argmax(np.all(np.isclose(qs[:, j:j + 1], target[j], atol=1e-9), axis=1)))


def test_synced_joints_arrive_together_on_a_straight_line():
    q0, target = np.array([0.0, 0.5, -1.0, 0.2]), np.array([1.2, 0.6, 0.3, 0.2])
    qs, vs = run_sync(q0, target, n_sync=4)
    assert np.allclose(qs[-1], target)
    # straight line in joint space: every joint has covered the same fraction of its move
    # (until the last 1e-4 rad, where smooth_step snaps each joint onto its target)
    frac = (qs[:, :3] - q0[:3]) / (target[:3] - q0[:3])
    assert np.abs(frac - frac[:, :1]).max() < 1e-3
    # ...so they all get to 99.9% of their move on the same tick
    t999 = [int(np.argmax(frac[:, j] >= 0.999)) for j in range(3)]
    assert max(t999) - min(t999) <= 1
    ticks = [arrival_tick(qs, target, j) for j in range(3)]
    # never faster or harder than the global limits, and no slower than the leading joint alone
    assert np.abs(vs).max() <= VMAX + 1e-9
    assert np.abs(np.diff(vs, axis=0)).max() <= AMAX * DT + 1e-9
    lead = int(np.argmax(np.abs(target[:3] - q0[:3])))           # joint 2: the longest move
    qs1, _ = run([q0[lead]], [target[lead]], n=600)               # that joint on its own
    assert max(ticks) == arrival_tick(qs1, [target[lead]], 0)


def test_unsynced_joint_moves_on_its_own():
    # joint 2 (e.g. the gripper) is outside the synced set: it keeps the full limits
    q0, target = [0.0, 0.0, 0.0], [1.5, 0.3, 0.3]
    qs, _ = run_sync(q0, target, n_sync=2)
    assert arrival_tick(qs, target, 2) < arrival_tick(qs, target, 1)


def test_sync_does_not_overshoot_a_joint_that_is_already_moving():
    # joint 1 is moving fast toward a target that is suddenly very close, while joint 0 has a
    # long way to go: scaling joint 1's deceleration down would carry it past its target
    q0, v0, target = [0.0, 0.0], [0.0, 0.8], [2.0, 0.12]
    qs, vs = run_sync(q0, target, n_sync=2, v0=v0)
    assert qs[:, 1].max() <= 0.12 + OVERSHOOT
    assert np.allclose(qs[-1], target)


def test_sync_min_share_keeps_slow_joint_brisk():
    # J1 moves 60 deg, the wrist (index 4) only 6 deg: plain sync would crawl it at 10 %
    from motion import sync_limits
    q, v = np.zeros(6), np.zeros(6)
    target = np.radians([60, 0, 0, 0, 6, 0])
    vm, am = sync_limits(q, v, target, 1.0, 3.0, n=5)
    assert np.isclose(vm[4], 0.1)
    vm, am = sync_limits(q, v, target, 1.0, 3.0, n=5, min_share=[0, 0, 0, 0.5, 0.5, 0.5])
    assert np.isclose(vm[4], 0.5) and np.isclose(am[4], 1.5)
    assert np.isclose(vm[0], 1.0) and vm[1] == 0     # XM joints unchanged

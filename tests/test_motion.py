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

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import robot_config as cfg
from dxl_bus import rad_to_tick, tick_to_rad
from kinematics import Arm, rpy_to_R, R_to_rpy, rot_error

arm = Arm(cfg.JOINTS, cfg.TOOL_XYZ, cfg.TOOL_RPY)
rng = np.random.default_rng(1)


def rand_q():
    return rng.uniform(arm.lo * 0.9, arm.hi * 0.9)


def test_rpy_roundtrip():
    for _ in range(200):
        rpy = rng.uniform([-np.pi, -1.5, -np.pi], [np.pi, 1.5, np.pi])
        assert np.allclose(R_to_rpy(rpy_to_R(*rpy)), rpy, atol=1e-9)


def test_rot_error_zero_and_recovers_rotation():
    R = rpy_to_R(0.3, -0.2, 1.0)
    assert np.allclose(rot_error(R, R), 0)
    from kinematics import axis_angle_R
    e = np.array([0.1, -0.4, 0.2])
    R2 = axis_angle_R(e / np.linalg.norm(e), np.linalg.norm(e)) @ R
    assert np.allclose(rot_error(R, R2), e, atol=1e-9)


def test_jacobian_matches_finite_difference():
    q = rand_q()
    J = arm.jacobian(q)
    T0 = arm.fk(q)
    h = 1e-6
    for i in range(arm.n):
        dq = np.zeros(arm.n); dq[i] = h
        T1 = arm.fk(q + dq)
        assert np.allclose((T1[:3, 3] - T0[:3, 3]) / h, J[:3, i], atol=1e-5)
        assert np.allclose(rot_error(T0[:3, :3], T1[:3, :3]) / h, J[3:, i], atol=1e-5)


def test_zero_pose_height():
    # with every placeholder offset along +Z, the zero pose is a vertical stack
    total = sum(j["origin_xyz"][2] for j in cfg.JOINTS) + cfg.TOOL_XYZ[2]
    assert np.isclose(arm.fk(np.zeros(arm.n))[2, 3], total)


@pytest.mark.parametrize("trial", range(25))
def test_ik_roundtrip(trial):
    q_true = rand_q()
    T_goal = arm.fk(q_true)
    q, ok, info = arm.ik(T_goal, q_true + rng.normal(0, 0.3, arm.n), orientation=True)
    assert ok, info
    T = arm.fk(q)
    assert np.linalg.norm(T[:3, 3] - T_goal[:3, 3]) < 1e-3
    assert np.linalg.norm(rot_error(T[:3, :3], T_goal[:3, :3])) < 1e-2
    assert np.all(q >= arm.lo - 1e-9) and np.all(q <= arm.hi + 1e-9)


def test_ik_unreachable_reports_failure():
    T = np.eye(4); T[:3, 3] = (2.0, 0, 0)  # 2 m away
    _, ok, _ = arm.ik(T, np.zeros(arm.n), orientation=False, restarts=1)
    assert not ok


@pytest.mark.parametrize("j", cfg.JOINTS, ids=lambda j: j["name"])
def test_tick_roundtrip(j):
    for q in np.linspace(*j["limits"], 11):
        assert abs(tick_to_rad(rad_to_tick(q, j), j) - q) < 0.006  # < 1 tick


def test_ik_soft_reaches_position_when_pose_is_infeasible():
    # drag the tool sideways while demanding the home orientation; the exact pose
    # may not exist, but the position must be reached with orientation kept close
    q = np.array(cfg.HOME)
    T0 = arm.fk(q)
    for k in range(1, 31):
        T = T0.copy()
        T[:3, 3] += np.array([0, 0.06, -0.03]) * k / 30
        q, ok, info = arm.ik_soft(T, q)
        assert ok, info
        assert info["pos_err"] < 5e-4
    assert info["rot_err"] < np.radians(10)

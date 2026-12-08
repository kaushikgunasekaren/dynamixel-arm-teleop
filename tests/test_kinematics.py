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
    # random pose inside the limits, avoiding the two singularities near the vertical zero
    # pose, where IK is ill-conditioned by nature: the fully stretched elbow (q3 = 0) and
    # the forearm roll axis lining up with the base yaw axis (forearm near vertical)
    while True:
        q = rng.uniform(arm.lo * 0.9, arm.hi * 0.9)
        roll_axis = arm.fk_all(q)[3][:3, :3] @ arm.axes[3]
        if abs(q[2]) > np.radians(10) and abs(roll_axis[2]) < np.cos(np.radians(20)):
            return q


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


def test_cad_pose_matches_cad():
    # joint axis points and the fingertip centre measured from ARM.step (mm, CAD frame);
    # the robot base frame sits 43.1 mm lower, at the bottom of the base bracket
    cad = [(0, 0, 0), (0, 0, 41.6), (0, -155.6, 172.2), (0, -255.2, 53.5), (0, -278.3, 26.0),
           (13.4, -357.1, 32.9)]
    # the forearm is mounted half a turn round from the CAD (robot_config J4 origin_rpy),
    # so the CAD drawing is CAD_POSE with J4 rolled 180 deg
    q = np.array(cfg.CAD_POSE[:arm.n]); q[3] = np.pi
    frames = arm.fk_all(q)
    for T, p in zip(frames, cad):
        assert np.allclose(T[:3, 3] * 1000 - [0, 0, 43.1], p, atol=0.05)
    assert np.allclose(frames[-1][:3, 2], [0, -1, 0])   # tool approaches along -Y
    # the forearm roll axis is the elbow -> wrist line
    d = np.subtract(cad[4], cad[2]); d /= np.linalg.norm(d)
    assert np.allclose(d, cfg.JOINTS[3]["axis"], atol=1e-3)


def test_home_keeps_the_gripper_level():
    # HOME bends the elbow less than the CAD (bracket limit) but must still point the tool
    # straight forward like the CAD pose, and lie inside the joint limits
    T = arm.fk(np.array(cfg.HOME[:arm.n]))
    assert np.allclose(T[:3, 2], [0, -1, 0], atol=1e-6)
    assert np.all(np.array(cfg.HOME[:arm.n]) >= arm.lo) and np.all(np.array(cfg.HOME[:arm.n]) <= arm.hi)


def test_zero_pose_is_vertical():
    # q = 0 is the calibration pose: every joint and the tool point on the Z axis, tool up
    frames = arm.fk_all(np.zeros(arm.n))
    for T in frames[:-1]:
        assert np.allclose(T[:2, 3], 0, atol=1e-4)   # CAD offsets are rounded to 0.1 mm
    assert np.allclose(frames[-1][:3, 2], [0, 0, 1])
    assert all(np.diff([T[2, 3] for T in frames[:-1]]) > 0)   # stacked upward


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


@pytest.mark.parametrize("j", cfg.SERVOS, ids=lambda j: j["name"])
def test_tick_roundtrip(j):
    for q in np.linspace(*j["limits"], 11):
        assert abs(tick_to_rad(rad_to_tick(q, j), j) - q) < 0.006  # < 1 tick


def test_ik_soft_reaches_position_when_pose_is_infeasible():
    # drag the tool sideways while demanding the home orientation; the exact pose
    # may not exist, but the position must be reached with orientation kept close
    q = np.array(cfg.HOME[:arm.n])
    T0 = arm.fk(q)
    for k in range(1, 31):
        T = T0.copy()
        T[:3, 3] += np.array([0.06, 0, -0.03]) * k / 30   # sideways and down
        q, ok, info = arm.ik_soft(T, q)
        assert ok, info
        assert info["pos_err"] < 5e-4
    assert info["rot_err"] < np.radians(10)


def test_server_moves_in_simulation():
    """Torque on + a joint command must move the simulated arm (guards the control loop)."""
    import time
    import server
    from dxl_bus import SimBus
    bus = SimBus(cfg.SERVOS)
    bus.q = list(cfg.HOME)               # ints on purpose: the loop must cope
    ctl = server.Controller(bus)
    try:
        ctl.set_torque(True)
        goal = np.array(cfg.HOME) + np.radians([20, -15, -20, 30, -25, -10])   # small moves from home
        ctl.speed_scale = 1.0
        ctl.set_target(goal)
        time.sleep(1.5)
        assert ctl.last_error == ""
        assert np.allclose(ctl.snapshot()["q"], goal, atol=np.radians(1))
    finally:
        ctl.close()

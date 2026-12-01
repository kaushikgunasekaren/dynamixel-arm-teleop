"""
Forward / inverse kinematics for a serial arm described joint-by-joint
(URDF style: fixed origin transform + revolute axis per joint).

FK : product of homogeneous transforms.
IK : damped-least-squares (Levenberg-Marquardt) on the geometric Jacobian,
     with joint-limit clamping and random restarts. Works for any joint layout,
     so it doesn't depend on the arm having a spherical wrist.

Conventions: metres and radians; transforms are 4x4 numpy arrays; "world" means the
robot base frame (robot_config.py: origin under the base bracket, Z up).
static/sim.js is a line-for-line JavaScript port of this file for the browser twin;
tests/test_sim_js.py checks that the two agree.
"""
from __future__ import annotations

import numpy as np


# ---------------------------------------------------------------- math helpers
def rpy_to_R(r, p, y):
    """Fixed-axis roll-pitch-yaw (URDF convention): R = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


def R_to_rpy(R):
    """Inverse of rpy_to_R. Returns (roll, pitch, yaw)."""
    sp = -R[2, 0]                      # R[2,0] = -sin(pitch)
    if abs(sp) < 1 - 1e-9:
        p = np.arcsin(sp)
        r = np.arctan2(R[2, 1], R[2, 2])
        y = np.arctan2(R[1, 0], R[0, 0])
    else:  # gimbal lock: roll and yaw are coupled, put it all in yaw
        p = np.copysign(np.pi / 2, sp)
        r = 0.0
        y = np.arctan2(-R[0, 1], R[1, 1])
    return np.array([r, p, y])


def axis_angle_R(axis, theta):
    """Rodrigues rotation about a unit axis."""
    k = np.asarray(axis, float)
    # K is the cross-product matrix of the axis: K @ v == np.cross(k, v)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(theta) * K + (1 - np.cos(theta)) * K @ K


def make_T(R=np.eye(3), p=(0, 0, 0)):
    """Build a 4x4 homogeneous transform from a rotation and a translation."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def rot_error(R_cur, R_goal):
    """Orientation error as a rotation vector (world frame), R_goal = exp(e) R_cur."""
    # R_err is the rotation that still has to be applied to get from current to goal.
    R_err = R_goal @ R_cur.T
    cos = np.clip((np.trace(R_err) - 1) / 2, -1, 1)
    ang = np.arccos(cos)               # how far to rotate
    # the skew-symmetric part of R_err holds sin(ang) * axis
    v = np.array([R_err[2, 1] - R_err[1, 2], R_err[0, 2] - R_err[2, 0], R_err[1, 0] - R_err[0, 1]])
    if ang < 1e-9:
        return 0.5 * v                 # tiny rotation: sin(ang) ~ ang
    if np.pi - ang < 1e-6:  # 180 deg: axis from the symmetric part
        B = (R_err + np.eye(3)) / 2
        axis = B[:, np.argmax(np.diag(B))]
        return ang * axis / np.linalg.norm(axis)
    return ang / (2 * np.sin(ang)) * v


# ----------------------------------------------------------------- arm model
class Arm:
    """
    A serial chain of revolute joints. Each joint dict needs:
      origin_xyz / origin_rpy  fixed transform from the previous joint frame (at q = 0)
      axis                     rotation axis in this joint's own frame
      limits                   (min, max) radians, used to clamp IK solutions
    plus a fixed tool transform from the last joint frame to the tool centre point.
    """

    def __init__(self, joints: list[dict], tool_xyz=(0, 0, 0), tool_rpy=(0, 0, 0)):
        self.n = len(joints)
        self.names = [j["name"] for j in joints]
        # precompute the fixed part of each joint's transform and its unit axis
        self.origins = [make_T(rpy_to_R(*j["origin_rpy"]), j["origin_xyz"]) for j in joints]
        self.axes = [np.asarray(j["axis"], float) / np.linalg.norm(j["axis"]) for j in joints]
        self.lo = np.array([j["limits"][0] for j in joints])
        self.hi = np.array([j["limits"][1] for j in joints])
        self.T_tool = make_T(rpy_to_R(*tool_rpy), tool_xyz)

    # ---- FK
    def fk_all(self, q):
        """Returns the list of world transforms [T_joint1, ..., T_jointN, T_tool]."""
        T = np.eye(4)
        frames = []
        for i in range(self.n):
            # move to joint i (fixed offset), then rotate by q[i] about its axis
            T = T @ self.origins[i] @ make_T(axis_angle_R(self.axes[i], q[i]))
            frames.append(T.copy())
        frames.append(T @ self.T_tool)   # finally the fixed offset to the tool point
        return frames

    def fk(self, q):
        """World transform of the tool centre point."""
        return self.fk_all(q)[-1]

    # ---- Jacobian (geometric, world frame, 6xN: [v; w])
    def jacobian(self, q, frames=None):
        """
        Column i says how the tool moves per radian of joint i:
          linear part   z_i x (p_tool - p_i)   (rotation about an axis through p_i)
          angular part  z_i
        where z_i is joint i's axis and p_i a point on it, both in world coordinates.
        """
        frames = frames or self.fk_all(q)
        p_e = frames[-1][:3, 3]
        J = np.zeros((6, self.n))
        for i in range(self.n):
            z = frames[i][:3, :3] @ self.axes[i]
            p = frames[i][:3, 3]
            J[:3, i] = np.cross(z, p_e - p)
            J[3:, i] = z
        return J

    # ---- IK
    def ik_soft(self, T_goal, q0, *, pos_tol=5e-4, max_iter=80, rot_weight=0.1):
        """
        Teleop IK: tool position must be reached, orientation is matched as closely
        as the arm allows (weighted least squares). Use for arms with < 6 DOF or
        near singularities, where an exact pose may not exist.
        Returns (q, ok, info); ok means the POSITION was reached.
        """
        q = np.clip(np.asarray(q0, float), self.lo, self.hi)
        lam = 1e-2                                   # damping, adapted below
        # Stage 1: minimise position error + rot_weight * orientation error together.
        # With 5 joints the 6D error usually can't reach zero, so this finds the
        # best compromise, which mostly fixes position and gets orientation close.
        for _ in range(max_iter):
            frames = self.fk_all(q)
            T = frames[-1]
            e = np.concatenate([T_goal[:3, 3] - T[:3, 3],
                                rot_weight * rot_error(T[:3, :3], T_goal[:3, :3])])
            J = self.jacobian(q, frames)
            J = np.vstack([J[:3], rot_weight * J[3:]])
            dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
            s = np.max(np.abs(dq))
            if s > 0.3:                              # cap the step at 0.3 rad per joint
                dq *= 0.3 / s
            q_new = np.clip(q + dq, self.lo, self.hi)
            T_new = self.fk(q_new)
            e_new = np.concatenate([T_goal[:3, 3] - T_new[:3, 3],
                                    rot_weight * rot_error(T_new[:3, :3], T_goal[:3, :3])])
            if np.linalg.norm(e_new) < np.linalg.norm(e):
                q, lam = q_new, max(lam / 2, 1e-4)   # improved: accept, trust the model more
            else:
                lam = min(lam * 4, 1.0)              # got worse: reject, damp harder
            if s < 1e-6:
                break                                # converged (steps have become tiny)
        # Stage 2: polish position only, starting from the orientation-aware solution,
        # so the tool tip lands exactly even if orientation can't be met
        q_pos, ok, _ = self.ik(T_goal, q, orientation=False, pos_tol=pos_tol,
                               max_iter=40, restarts=0)
        T = self.fk(q_pos)
        return q_pos, ok, dict(pos_err=float(np.linalg.norm(T_goal[:3, 3] - T[:3, 3])),
                               rot_err=float(np.linalg.norm(rot_error(T[:3, :3], T_goal[:3, :3]))))

    def ik(self, T_goal, q0, *, orientation=True, pos_tol=1e-4, rot_tol=1e-3,
           max_iter=200, restarts=8, rot_weight=0.2, seed=0):
        """
        Solve for joint angles reaching T_goal (4x4), starting at q0.

        orientation=False solves position only (useful if the arm has <6
        effective DOF for the target, or you only care about the tool tip).
        rot_weight trades metres vs radians in the error (0.2 => 1 rad ~ 20 cm).

        Returns (q, ok, info). On failure q is the best attempt found.
        """
        rng = np.random.default_rng(seed)            # fixed seed: same answer every time
        best = (None, np.inf)
        q0 = np.clip(np.asarray(q0, float), self.lo, self.hi)
        # attempt 0 starts from q0 (usually the current pose, so the arm doesn't flip
        # to another solution branch); later attempts start from random poses
        for attempt in range(restarts + 1):
            q = q0.copy() if attempt == 0 else rng.uniform(self.lo, self.hi)
            lam = 1e-2
            for _ in range(max_iter):
                frames = self.fk_all(q)
                T = frames[-1]
                e_p = T_goal[:3, 3] - T[:3, 3]              # position error (m)
                e_r = rot_error(T[:3, :3], T_goal[:3, :3])   # orientation error (rad)
                ok = np.linalg.norm(e_p) < pos_tol and (not orientation or np.linalg.norm(e_r) < rot_tol)
                if ok:
                    return q, True, dict(pos_err=float(np.linalg.norm(e_p)),
                                         rot_err=float(np.linalg.norm(e_r)), attempts=attempt + 1)
                J = self.jacobian(q, frames)
                if orientation:
                    e = np.concatenate([e_p, rot_weight * e_r])
                    J = np.vstack([J[:3], rot_weight * J[3:]])
                else:
                    e, J = e_p, J[:3]                    # position rows only
                # Damped least squares step: like a pseudo-inverse, but lam keeps the
                # step bounded near singularities (e.g. arm fully stretched)
                dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(len(e)), e)
                # limit step size so the linearisation stays valid
                s = np.max(np.abs(dq))
                if s > 0.3:
                    dq *= 0.3 / s
                q_new = np.clip(q + dq, self.lo, self.hi)  # respect joint limits
                # adapt damping (LM style)
                T_new = self.fk(q_new)
                e_new = np.concatenate([T_goal[:3, 3] - T_new[:3, 3],
                                        rot_weight * rot_error(T_new[:3, :3], T_goal[:3, :3])]) \
                    if orientation else T_goal[:3, 3] - T_new[:3, 3]
                if np.linalg.norm(e_new) < np.linalg.norm(e):
                    q, lam = q_new, max(lam / 2, 1e-4)
                else:
                    lam = min(lam * 4, 1.0)
            # this attempt didn't converge: remember it if it got closest so far
            err = np.linalg.norm(e)
            if err < best[1]:
                best = (q.copy(), err)
        return best[0], False, dict(err=float(best[1]), attempts=restarts + 1)


def pose_to_T(xyz, rpy):
    """(x, y, z) + (roll, pitch, yaw) -> 4x4 transform."""
    return make_T(rpy_to_R(*rpy), xyz)


def T_to_pose(T):
    """4x4 transform -> (xyz, rpy)."""
    return T[:3, 3].copy(), R_to_rpy(T[:3, :3])

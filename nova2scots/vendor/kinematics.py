"""
Nova 2 forward/inverse kinematics from Dobot's URDF (dobot_rviz/nova2_robot.urdf).

Units: joints in degrees, positions in mm. Validated against the controller's
GetPose() on both arms (agreement within ~0.5 mm).

    flange_pose(q)          -> 4x4 flange transform in the base frame
    jacobian(q)             -> 6x6 geometric Jacobian (mm/rad, rad/rad)
    conditioning(q)         -> condition number (lower = further from singularity)
    ik(T_target, seed)      -> joint solution near seed, or None
"""

import math

import numpy as np

from . import pose_math as pm


# URDF joint origins: (xyz in m, rpy in rad); every joint rotates about local z.
_JOINTS = [
    ((0.0, 0.0, 0.2234), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (1.5708, 1.5708, 0.0)),
    ((-0.28, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ((-0.22501, 0.0, 0.1175), (0.0, 0.0, -1.5708)),
    ((0.0, -0.12, 0.0), (1.5708, 0.0, 0.0)),
    ((0.0, 0.088004, 0.0), (-1.5708, 0.0, 0.0)),
]
# J3 +-156: Nova 2 user guide V1.5 (2023-12-21) Appendix A (user 2026-12-30); the URDF says +-2.79 rad (160)
JOINT_LIMITS_DEG = [(-360, 360), (-180, 180), (-156, 156), (-360, 360), (-360, 360), (-360, 360)]
ROT_WEIGHT_MM = 100.0   # 1 rad of orientation error weighs like 100 mm in IK
COND_ROT_WEIGHT_MM = 1000.0  # conditioning in m / rad units (as reported to operators)


def _origin(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = pm.rot_z(math.degrees(rpy[2])) @ pm.rot_y(math.degrees(rpy[1])) @ pm.rot_x(math.degrees(rpy[0]))
    T[:3, 3] = np.array(xyz) * 1000.0
    return T


_ORIGINS = [_origin(*j) for j in _JOINTS]


def joint_frames(q):
    """Frames of joints 1..6 (after their rotation) in the base frame."""
    T = np.eye(4)
    frames = []
    for origin, angle in zip(_ORIGINS, q):
        Rz = np.eye(4)
        Rz[:3, :3] = pm.rot_z(angle)
        T = T @ origin @ Rz
        frames.append(T.copy())
    return frames


def flange_pose(q):
    return joint_frames(q)[-1]


def jacobian(q):
    frames = joint_frames(q)
    p = frames[-1][:3, 3]
    J = np.zeros((6, 6))
    for i, F in enumerate(frames):
        z, o = F[:3, 2], F[:3, 3]
        J[:3, i] = np.cross(z, p - o)
        J[3:, i] = z
    return J


def conditioning(q):
    """Condition number of the Jacobian in m / rad units (lower = further from singularity)."""
    J = jacobian(q).copy()
    J[3:, :] *= COND_ROT_WEIGHT_MM
    s = np.linalg.svd(J, compute_uv=False)
    return float(s[0] / s[-1])


def pose_error(T, T_target):
    dp = T_target[:3, 3] - T[:3, 3]
    dr = pm.matrix_to_rotvec(T_target[:3, :3] @ T[:3, :3].T)
    return np.concatenate([dp, dr * ROT_WEIGHT_MM])


def ik(T_target, seed, tcp=None, iters=300, tol=1e-3):
    """
    Damped least-squares IK. T_target is the flange pose, or the TCP pose when
    `tcp` (4x4 flange->TCP) is given. Returns joints in degrees or None.
    """
    tcp_inv = None if tcp is None else pm.invert_transform(tcp)
    T_flange_target = T_target if tcp_inv is None else T_target @ tcp_inv
    q = np.array(seed, dtype=float)
    for _ in range(iters):
        e = pose_error(flange_pose(q), T_flange_target)
        if np.linalg.norm(e) < tol:
            if all(lo <= v <= hi for v, (lo, hi) in zip(q, JOINT_LIMITS_DEG)):
                return q
            return None
        J = jacobian(q).copy()
        J[3:, :] *= ROT_WEIGHT_MM
        dq = J.T @ np.linalg.solve(J @ J.T + 1.0 * np.eye(6), e)
        q = q + np.degrees(dq)
    return None

"""
Pose math shared by the teleop bridges and the TCP calibration tools.

Dobot poses are [x, y, z, rx, ry, rz] in mm and degrees. The rotation
convention is selected by EULER_CONVENTION:

    "xyz_fixed": R = Rz(rz) @ Ry(ry) @ Rx(rx)   (default, Dobot CR/Nova)
    "zyx_fixed": R = Rx(rx) @ Ry(ry) @ Rz(rz)

The TCP calibration prints the residual for both conventions, so the
correct one can be confirmed on the real robot (the wrong one gives a
residual of several millimeters or more).
"""

import math

import numpy as np


EULER_CONVENTION = "xyz_fixed"


# ---------- Elementary rotations ----------

def rot_x(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# ---------- Euler <-> matrix ----------

def rpy_to_matrix(rx, ry, rz, convention=None):
    convention = convention or EULER_CONVENTION
    if convention == "xyz_fixed":
        return rot_z(rz) @ rot_y(ry) @ rot_x(rx)
    if convention == "zyx_fixed":
        return rot_x(rx) @ rot_y(ry) @ rot_z(rz)
    raise ValueError(f"Unknown Euler convention: {convention}")


def matrix_to_rpy_branches(R, convention=None):
    """Return both Euler solutions [(rx, ry, rz), ...] in degrees."""
    convention = convention or EULER_CONVENTION
    if convention == "xyz_fixed":
        # R = Rz Ry Rx: R[2,0] = -sin(ry)
        ry = math.asin(max(-1.0, min(1.0, -R[2, 0])))
        if abs(math.cos(ry)) < 1e-9:
            rx = 0.0
            rz = math.atan2(-R[0, 1], R[1, 1])
        else:
            rx = math.atan2(R[2, 1], R[2, 2])
            rz = math.atan2(R[1, 0], R[0, 0])
    elif convention == "zyx_fixed":
        # R = Rx Ry Rz: R[0,2] = sin(ry)
        ry = math.asin(max(-1.0, min(1.0, R[0, 2])))
        if abs(math.cos(ry)) < 1e-9:
            rz = 0.0
            rx = math.atan2(R[2, 1], R[1, 1])
        else:
            rx = math.atan2(-R[1, 2], R[2, 2])
            rz = math.atan2(-R[0, 1], R[0, 0])
    else:
        raise ValueError(f"Unknown Euler convention: {convention}")

    first = tuple(math.degrees(v) for v in (rx, ry, rz))
    second = (first[0] + 180.0, 180.0 - first[1], first[2] + 180.0)
    return [first, second]


def _wrap_near(angle, reference):
    """Shift angle by multiples of 360 so it is closest to reference."""
    return angle + 360.0 * round((reference - angle) / 360.0)


def matrix_to_rpy(R, reference=None, convention=None):
    """
    Convert a rotation matrix to Dobot (rx, ry, rz) in degrees.

    With a reference rpy, pick the Euler branch and 360-degree wrapping
    closest to it. This keeps consecutive ServoP targets continuous so the
    controller never sees an artificial +/-360 degree jump.
    """
    branches = matrix_to_rpy_branches(R, convention)
    if reference is None:
        rx, ry, rz = branches[0]
        return [_wrap_near(rx, 0.0), _wrap_near(ry, 0.0), _wrap_near(rz, 0.0)]

    best, best_cost = None, None
    for branch in branches:
        candidate = [_wrap_near(a, r) for a, r in zip(branch, reference)]
        cost = sum((a - r) ** 2 for a, r in zip(candidate, reference))
        if best_cost is None or cost < best_cost:
            best, best_cost = candidate, cost
    return best


# ---------- Homogeneous transforms ----------

def pose_to_matrix(pose, convention=None):
    """[x, y, z, rx, ry, rz] (mm, deg) -> 4x4 transform."""
    T = np.eye(4)
    T[:3, :3] = rpy_to_matrix(pose[3], pose[4], pose[5], convention)
    T[:3, 3] = pose[:3]
    return T


def matrix_to_pose(T, reference=None, convention=None):
    """4x4 transform -> [x, y, z, rx, ry, rz], continuous with reference."""
    ref_rpy = None if reference is None else reference[3:6]
    rpy = matrix_to_rpy(T[:3, :3], ref_rpy, convention)
    return [float(T[0, 3]), float(T[1, 3]), float(T[2, 3])] + rpy


def invert_transform(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


# ---------- TCP ----------

def tcp_matrix(offset):
    """TCP offset [x, y, z, rx, ry, rz] in the flange frame -> 4x4."""
    return pose_to_matrix(offset)


def flange_to_tcp(T_flange, T_tcp_offset):
    return T_flange @ T_tcp_offset


def tcp_to_flange(T_tcp, T_tcp_offset):
    return T_tcp @ invert_transform(T_tcp_offset)


# ---------- Quaternions (ROS x, y, z, w order) ----------

def quat_to_matrix(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return [x, y, z, w]


# ---------- Rotation vectors ----------

def matrix_to_rotvec(R):
    """Rotation matrix -> rotation vector (axis * angle, radians)."""
    cos_angle = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    angle = math.acos(cos_angle)
    if angle < 1e-9:
        return np.zeros(3)
    if math.pi - angle < 1e-6:
        # Near 180 degrees: axis from the largest diagonal term.
        i = int(np.argmax(np.diag(R)))
        axis = np.zeros(3)
        axis[i] = math.sqrt(max(0.0, (R[i, i] + 1.0) / 2.0))
        for j in range(3):
            if j != i:
                axis[j] = R[i, j] / (2.0 * axis[i])
        return axis / np.linalg.norm(axis) * angle
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return axis / (2.0 * math.sin(angle)) * angle


def rotvec_to_matrix(v):
    angle = float(np.linalg.norm(v))
    if angle < 1e-12:
        return np.eye(3)
    k = np.asarray(v) / angle
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


# ---------- Pivot (TCP) calibration ----------

def solve_pivot_calibration(flange_poses, convention=None):
    """
    Solve the TCP offset from flange poses that all touch one fixed point.

    For each pose i: R_i @ p_tcp + t_i = p_fixed
    Stack as [R_i  -I] @ [p_tcp; p_fixed] = -t_i and solve least squares.

    Returns (p_tcp in flange frame [mm], p_fixed in base frame [mm],
             per-pose errors [mm], rms error [mm]).
    """
    if len(flange_poses) < 4:
        raise ValueError("Pivot calibration needs at least 4 poses")

    A, b, frames = [], [], []
    for pose in flange_poses:
        T = pose_to_matrix(pose, convention)
        frames.append(T)
        A.append(np.hstack([T[:3, :3], -np.eye(3)]))
        b.append(-T[:3, 3])
    A = np.vstack(A)
    b = np.concatenate(b)

    solution, *_ = np.linalg.lstsq(A, b, rcond=None)
    p_tcp, p_fixed = solution[:3], solution[3:]

    errors = [
        float(np.linalg.norm(T[:3, :3] @ p_tcp + T[:3, 3] - p_fixed))
        for T in frames
    ]
    rms = math.sqrt(sum(e * e for e in errors) / len(errors))
    return p_tcp, p_fixed, errors, rms


def orientation_spread_deg(flange_poses, convention=None):
    """Largest angle between any two recorded flange orientations."""
    Rs = [pose_to_matrix(p, convention)[:3, :3] for p in flange_poses]
    spread = 0.0
    for i in range(len(Rs)):
        for j in range(i + 1, len(Rs)):
            angle = np.linalg.norm(matrix_to_rotvec(Rs[i].T @ Rs[j]))
            spread = max(spread, math.degrees(angle))
    return spread

"""
da Vinci instrument kinematics: Nova 2 flange {0} -> instrument tip {4}, exactly as in
O. Abdelshafi Mohamed, "Forward Kinematics of the Dual-Arm Surgical Instruments: Robot Flange to Right
Knife Tip and Left Gripper Tip", Nov 2026 (docs/instrument_kinematics.pdf):

    0T4 = 0T1 1T2(theta1) 2T3(theta2) 3T4(theta3)                                    (eq. 1)

    0T1   mount, eq. 8 (right: knife, left: gripper, box turned 180 deg about the flange z)
    1T2   shaft roll theta1 about +z1, then c along +z1                             (eq. 10)
    2T3   wrist pitch theta2 about +x2, then d along +z3                            (eq. 13)
    3T4   distal yaw theta3 about +y3, then e along +z4                             (eq. 16)

Lengths in mm, angles in RADIANS inside this module (ROS JointState convention, as published by
instrument_state.py); helpers accept degrees where named *_deg. Geometry comes from the config
(PDF Table 1): a = 20.68, b = 31.85, c = 571.5, d = 9.0, e = 26.6 (knife) / 9.6 (gripper).
"""

from dataclasses import dataclass

import numpy as np

ARMS = ("right", "left")


@dataclass(frozen=True)
class Geometry:
    a: float          # lateral mount offset (right +y0, left -y0)
    b: float          # depth mount offset (+z0)
    c: float          # main shaft length (+z1)
    d: float          # pitch-to-yaw link (+z3)
    e: float          # yaw-to-tip link (+z4): knife 26.6, gripper 9.6

    @classmethod
    def from_config(cls, cfg, arm):
        g = cfg["instrument"]
        return cls(g["a"], g["b"], g["c"], g["d"], cfg["arms"][arm]["instrument_e"])


def _T(R, p):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


# ---------------------------------------------------------------- the four transforms
def T01(arm, g):
    """Flange -> instrument base, eq. 8 (rotation eqs. 6-7)."""
    if arm == "right":
        return _T([[0, 0, -1], [0, 1, 0], [1, 0, 0]], [0, g.a, g.b])
    if arm == "left":
        return _T([[0, 0, 1], [0, -1, 0], [1, 0, 0]], [0, -g.a, g.b])
    raise ValueError(arm)


def T12(theta1, g):
    """Shaft roll about +z1 and the shaft length c along +z1, eq. 10."""
    c1, s1 = np.cos(theta1), np.sin(theta1)
    return _T([[c1, -s1, 0], [s1, c1, 0], [0, 0, 1]], [0, 0, g.c])


def T23(theta2, g):
    """Wrist pitch about +x2; d along the rotated +z3, eq. 13."""
    c2, s2 = np.cos(theta2), np.sin(theta2)
    return _T([[1, 0, 0], [0, c2, -s2], [0, s2, c2]], [0, -g.d * s2, g.d * c2])


def T34(theta3, g):
    """Distal yaw about +y3; e along the rotated +z4, eq. 16."""
    c3, s3 = np.cos(theta3), np.sin(theta3)
    return _T([[c3, 0, s3], [0, 1, 0], [-s3, 0, c3]], [g.e * s3, 0, g.e * c3])


def flange_to_tip(arm, g, theta=(0.0, 0.0, 0.0)):
    """0T4 = 0T1 1T2 2T3 3T4 (eq. 1); theta = (roll, pitch, yaw) in rad."""
    t1, t2, t3 = theta
    return T01(arm, g) @ T12(t1, g) @ T23(t2, g) @ T34(t3, g)


def flange_to_tip_closed_form(arm, g, theta=(0.0, 0.0, 0.0)):
    """The PDF's expanded result: eq. 32 (right) / eq. 37 (left). Used to cross-check the product."""
    c1, s1 = np.cos(theta[0]), np.sin(theta[0])
    c2, s2 = np.cos(theta[1]), np.sin(theta[1])
    c3, s3 = np.cos(theta[2]), np.sin(theta[2])
    a, b, c, d, e = g.a, g.b, g.c, g.d, g.e
    if arm == "right":
        R = [[c2 * s3, -s2, -c2 * c3],
             [s1 * c3 + c1 * s2 * s3, c1 * c2, s1 * s3 - c1 * s2 * c3],
             [c1 * c3 - s1 * s2 * s3, -s1 * c2, c1 * s3 + s1 * s2 * c3]]
        p = [-c - d * c2 - e * c2 * c3,
             a - d * c1 * s2 + e * s1 * s3 - e * c1 * s2 * c3,
             b + d * s1 * s2 + e * c1 * s3 + e * s1 * s2 * c3]
    elif arm == "left":
        R = [[-c2 * s3, s2, c2 * c3],
             [-s1 * c3 - c1 * s2 * s3, -c1 * c2, -s1 * s3 + c1 * s2 * c3],
             [c1 * c3 - s1 * s2 * s3, -s1 * c2, c1 * s3 + s1 * s2 * c3]]
        p = [c + d * c2 + e * c2 * c3,
             -a + d * c1 * s2 - e * s1 * s3 + e * c1 * s2 * c3,
             b + d * s1 * s2 + e * c1 * s3 + e * s1 * s2 * c3]
    else:
        raise ValueError(arm)
    return _T(R, p)


# ---------------------------------------------------------------- helpers used by planning / safety
def tip_offset(arm, g, theta=(0.0, 0.0, 0.0)):
    """Tip position in the flange frame (mm) for wrist angles theta (rad)."""
    return flange_to_tip(arm, g, theta)[:3, 3]


def shaft_direction_flange(arm, g, theta1=0.0):
    """Unit vector along the shaft from the tip back toward the instrument box (flange frame)."""
    return -(T01(arm, g) @ T12(theta1, g))[:3, 2]


def wrist_tip_displacement(arm, g, pitch_limit, yaw_limit, n=41):
    """Largest tip displacement (mm) from the straight wrist over |pitch| <= pitch_limit, |yaw| <= yaw_limit (rad)."""
    p0 = tip_offset(arm, g)
    worst = 0.0
    for t2 in np.linspace(-pitch_limit, pitch_limit, n):
        for t3 in np.linspace(-yaw_limit, yaw_limit, n):
            worst = max(worst, float(np.linalg.norm(tip_offset(arm, g, (0.0, t2, t3)) - p0)))
    return worst

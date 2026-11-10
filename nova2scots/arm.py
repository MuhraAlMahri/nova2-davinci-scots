"""
One Nova 2 arm with its instrument (arm base frame, mm, joints in deg, wrist angles in rad).

The flange orientation is held at the start orientation (arms.<arm>.start_joints_deg), so for planning the
tip only translates and the controller state is the tip position. The tip is ALWAYS computed from the wrist
angles (theta = roll, pitch, yaw; measured by instrument_state.py on the robot, straight = 0 in task a):

    tip(q, theta) = flange_pose(q) @ flange_to_tip(arm, theta)          (PDF eq. 1)

Adapted from rob8501_safe_teleop/safe_teleop/arm.py (this group, 2026-11): the fixed TCP / mirror
placeholder is replaced by the PDF chain with live wrist angles; reach_keepouts moves to a later block.
"""

import numpy as np

from . import instrument as ins
from .vendor import kinematics as kin

STRAIGHT = (0.0, 0.0, 0.0)


class Arm:
    def __init__(self, cfg, name):
        self.cfg, self.name = cfg, name
        self.geo = ins.Geometry.from_config(cfg, name)
        self.q_start = np.array(cfg.arms[name].start_joints_deg, float)
        self.R_flange = kin.flange_pose(self.q_start)[:3, :3]
        self.T_straight = ins.flange_to_tip(name, self.geo)
        self.R_tip = self.R_flange @ self.T_straight[:3, :3]

    def T_tcp(self, theta=STRAIGHT):
        return ins.flange_to_tip(self.name, self.geo, theta)

    def tip(self, q, theta=STRAIGHT):
        """Tip position in this arm's base frame."""
        return (kin.flange_pose(q) @ self.T_tcp(theta))[:3, 3]

    def shaft(self, q, theta=STRAIGHT):
        """(tip, housing end of the exposed shaft) in the base frame. The straight part of the shaft runs from
        the wrist {2} back along -z1; with a bent wrist the short links d + e are added at the tip side."""
        F = kin.flange_pose(q)
        g, I = self.geo, self.cfg.instrument
        T1 = F @ ins.T01(self.name, g)
        housing_end = (T1 @ [0.0, 0.0, I.housing.z[1], 1.0])[:3]
        return (F @ self.T_tcp(theta))[:3, 3], housing_end

    def ik(self, p_tip, seed, theta=STRAIGHT):
        """Joints putting the tip at p_tip with the held flange orientation (wrist at theta), or None."""
        T = np.eye(4)
        T_tcp = self.T_tcp(theta)
        T[:3, :3], T[:3, 3] = self.R_flange @ T_tcp[:3, :3], p_tip
        return kin.ik(T, seed, tcp=T_tcp)

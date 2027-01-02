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

# (coop.edge_roll, 2027-01-02, user: "ensure that the blade direction is in the direction of the cut so that the sharp
# side actually cuts") the knife instrument's roll about its own shaft now, deg, per arm name, in THIS process: the
# planner sets it as it plans, the run's loop from the planner's messages (online.roll), so every Arm's wrist() (the
# simulated arms' read-back, the real path's wrist commands per joint target, the monitors) has it. Only with a
# straight held wrist (pitch = yaw = 0): the roll then turns the blade about the shaft, the tip and the shaft stay.
ROLL_DEG = {}


def set_roll(arm, deg):
    ROLL_DEG[arm] = float(deg)


def roll_ok(theta_held):
    """A roll leaves the tip where it is: the held wrist is straight in pitch and yaw."""
    return not np.any(np.abs(np.asarray(theta_held, float)[1:]) > 1e-12)


def tilt_rotation(rpy_deg):
    """Rotation (flange frame) applied to the held tool orientation: arms.<arm>.tool_tilt_deg = [rx, ry, rz] (deg, about
    the flange x, then y, then z). None / zeros = the teleop start orientation."""
    if not rpy_deg:
        return np.eye(3)
    rx, ry, rz = np.radians(np.asarray(rpy_deg, float))
    Rx = np.array([[1, 0, 0], [0, np.cos(rx), -np.sin(rx)], [0, np.sin(rx), np.cos(rx)]])
    Ry = np.array([[np.cos(ry), 0, np.sin(ry)], [0, 1, 0], [-np.sin(ry), 0, np.cos(ry)]])
    Rz = np.array([[np.cos(rz), -np.sin(rz), 0], [np.sin(rz), np.cos(rz), 0], [0, 0, 1]])
    return Rx @ Ry @ Rz


def _axis_rotation(axis, deg):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    t = np.radians(deg)
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K


class Arm:
    def __init__(self, cfg, name):
        from .geometry import base_yaw_rotation
        self.cfg, self.name = cfg, name
        # positions in and out of this class are in the PLANNING frame (world-aligned, origin at the base); the
        # robot's own base frame differs by the measured base yaw (robots.<arm>_base_yaw_deg)
        self.R_yaw = base_yaw_rotation(cfg, name)
        self.geo = ins.Geometry.from_config(cfg, name)
        self.q_start = np.array(cfg.arms[name].start_joints_deg, float)
        self.R_flange = kin.flange_pose(self.q_start)[:3, :3] @ tilt_rotation(cfg.arms[name].get("tool_tilt_deg"))
        # held wrist (rad): straight, or arms.<arm>.held_wrist_deg (T8 side cut, 2026-11-19: the knife blade laid flat /
        # the gripper jaws level); every tip / shaft / IK below uses it unless measured angles are passed
        self.theta_held = np.radians(np.asarray(cfg.arms[name].get("held_wrist_deg") or STRAIGHT, float))
        self.T_straight = ins.flange_to_tip(name, self.geo)
        # arms.<arm>.shaft_roll_deg (user 2026-12-31, after the real tube_cut self-collision: let the gripper arm fold
        # less): the held instrument turned about its own shaft (+ toward the tip) by this angle. The shaft line and
        # the tip stay; set held_wrist_deg's roll to minus it as well, so the jaws keep their world orientation.
        self.shaft_roll = float(cfg.arms[name].get("shaft_roll_deg") or 0.0)
        self.R_flange_unrolled = self.R_flange
        if self.shaft_roll:
            self.R_flange = self.R_flange @ _axis_rotation(self.T_straight[:3, 2], self.shaft_roll)
        self.R_tip = self.R_flange @ self.T_straight[:3, :3]
        # remote centre of motion (task_setups/rcm, nova2scots/rcm.py): the tool PIVOTS about a fixed point instead of
        # holding its orientation; ik() then puts the shaft through port + lateral_cmd (the commanded sideways offset)
        self.pivot = None
        self.lateral_cmd = np.zeros(2)
        if (cfg.get("rcm") or {}).get("enabled"):
            from . import rcm
            self.pivot = rcm.pivot_for(cfg, self)

    def T_tcp(self, theta=None):
        T = ins.flange_to_tip(self.name, self.geo, self.theta_held if theta is None else theta)
        # 2026-12-12: arms.<arm>.tip_touch_offset = (real tip - model tip) in the WORLD (mm), measured by touching known
        # points with the instrument held as in the task (set per task: tasks.<t>.tip_touch_offset, config.for_task).
        # The tool orientation is held, so it is a constant shift of the tip in the flange frame.
        off = self.cfg.arms[self.name].get("tip_touch_offset")
        if off is not None:
            T = T.copy()
            T[:3, 3] += (self.R_yaw @ self.R_flange).T @ np.asarray(off, float)
        return T

    def wrist(self, q):
        """The wrist angles (rad) the task holds at joints q: theta_held, or with a held blade under rcm
        (rcm.arms.<arm>.blade) the angles that keep the blade's world orientation for this shaft direction."""
        if self.pivot is not None and self.pivot.blade_R is not None:
            return self.pivot.wrist(np.asarray(q, float))
        th = self.theta_held.copy()
        r = ROLL_DEG.get(self.name)
        if r and roll_ok(th):           # (coop.edge_roll) the knife's roll now: the blade turned about the shaft
            th[0] += np.radians(r)
        return th

    def edge(self, q, roll_deg=0.0):
        """(world axes) the way the knife blade's SHARP edge faces (-y4; seen on the arm 2026-11-27, mjscene) and the
        blade axis z4 at joints q with the instrument rolled by roll_deg on the held wrist."""
        from .vendor import kinematics as kin
        th = self.theta_held.copy()
        th[0] += np.radians(roll_deg)
        R = self.R_yaw @ (kin.flange_pose(np.asarray(q, float)) @ self.T_tcp(th))[:3, :3]
        return -R[:, 1], R[:, 2]

    def tip_base(self, q, theta=None):
        """Tip position in the robot's own base frame (what its controller sees)."""
        return (kin.flange_pose(q) @ self.T_tcp(self.wrist(q) if theta is None else theta))[:3, 3]

    def tip(self, q, theta=None):
        """Tip position in this arm's planning frame (world-aligned, origin at the base)."""
        return self.R_yaw @ self.tip_base(q, theta)

    def shaft(self, q, theta=None):
        """(tip, housing end of the exposed shaft) in the base frame. The straight part of the shaft runs from
        the wrist {2} back along -z1; with a bent wrist the short links d + e are added at the tip side."""
        F = kin.flange_pose(q)
        g, I = self.geo, self.cfg.instrument
        T1 = F @ ins.T01(self.name, g)
        housing_end = (T1 @ [0.0, 0.0, I.housing.z[1], 1.0])[:3]
        theta = self.wrist(q) if theta is None else theta
        return self.R_yaw @ (F @ self.T_tcp(theta))[:3, 3], self.R_yaw @ housing_end

    def ik(self, p_tip, seed, theta=None, lateral=None):
        """Joints putting the tip at p_tip with the held flange orientation (wrist at theta), or None. With a pivot
        (rcm): the tool turned so the shaft passes through the pivot point + lateral (default lateral_cmd)."""
        if self.pivot is not None:
            if seed is self.q_start or np.array_equal(seed, self.q_start):     # no nearby solution given: start from
                near = self.pivot.seed_near(p_tip)                             # the nearest pose of the reach sweep
                seed = seed if near is None else near
            return self.pivot.ik(p_tip, seed, self.lateral_cmd if lateral is None else lateral)
        T = np.eye(4)
        T_tcp = self.T_tcp(theta)
        T[:3, :3], T[:3, 3] = self.R_flange @ T_tcp[:3, :3], self.R_yaw.T @ np.asarray(p_tip, float)
        return kin.ik(T, seed, tcp=T_tcp)

    def singularity_ok(self, q):
        """Clear of the Nova user guide's three singularities (V1.5 sec. 4, user 2026-12-31: "make sure the robot avoids
        them"): elbow (|J3| >= reach.j3_min), wrist (J5 >= reach.j5_min from 0 / 180: J4 and J6 parallel), shoulder (the
        J5-J6 wrist point >= reach.shoulder_min_mm from the plane of the J1 and J2 axes), and the Jacobian's condition
        number <= reach.cond_max."""
        from .selfcollision import shoulder_distance
        s = self.cfg.reach
        j5 = abs((q[4] + 90.0) % 180.0 - 90.0)
        return (abs(q[2]) >= s.j3_min and j5 >= s.j5_min and kin.conditioning(q) <= s.cond_max
                and shoulder_distance(q) >= float(s.get("shoulder_min_mm", 0.0)))


def check_workspace(cfg, arm, box, step=10.0):
    """Sweep the tip over `box` (this arm's base frame) and report the points without a singularity-safe IK.
    Returns (ok_fraction, bad_points, n_points). Serpentine order: each IK starts next to the last solution
    (one continuous branch, as the robot would move). From rob8501 safe_teleop/arm.py."""
    a = Arm(cfg, arm)
    lo, hi = box.lo, box.hi
    xs, ys, zs = (np.arange(lo[i], hi[i] + 1e-6, step) for i in range(3))
    seed = a.ik(np.clip(a.tip(a.q_start), lo, hi), a.q_start)
    seed = a.q_start if seed is None else seed
    bad, n = [], 0
    for iz, z in enumerate(zs):
        for iy, y in enumerate(ys if iz % 2 == 0 else ys[::-1]):
            for x in (xs if (iy + iz) % 2 == 0 else xs[::-1]):
                n += 1
                q = a.ik([x, y, z], seed)
                if q is None or not a.singularity_ok(q):
                    bad.append((x, y, z))
                else:
                    seed = q
    return 1.0 - len(bad) / n, np.array(bad).reshape(-1, 3), n


def reach_keepouts(cfg, arm):
    """Keep-out boxes (WORLD frame) over the workspace points where this arm has no singularity-safe IK, grouped
    in y bands x z bands (reach.band, reach.z_band) and grown by one sample step. Cached in results/cache/reach_<arm>.json (keyed by the inputs).
    From rob8501 safe_teleop/arm.py."""
    import hashlib
    import json
    from .config import ROOT
    from .geometry import Box, base_pose, world_in_arm

    r = cfg.reach
    box = world_in_arm(cfg, arm).workspace
    key = json.dumps([box.lo.tolist(), box.hi.tolist(), cfg.arms[arm].start_joints_deg, dict(cfg.instrument),
                      cfg.arms[arm].instrument_e, dict(r), base_pose(cfg, arm).round(6).tolist(),
                      cfg.arms[arm].get("tool_tilt_deg"), cfg.arms[arm].get("tip_touch_offset")],
                     sort_keys=True, default=str)
    digest = hashlib.sha1(key.encode()).hexdigest()[:12]
    cache = ROOT / "results" / "cache" / f"reach_{arm}_{digest}.json"     # one file per input set
    if cache.exists():
        data = json.loads(cache.read_text())
        if data.get("key") == digest:
            return [Box(b[0], b[1], b[2]) for b in data["boxes"]], data["safe_fraction"]
    frac, bad, _ = check_workspace(cfg, arm, box, r.step)
    boxes = []
    if len(bad):
        bad = bad + base_pose(cfg, arm)[:3, 3]                     # back to world
        zb = float(r.get("z_band") or 1e9)                        # (no z_band: one box per y band, as before)
        k = 0
        for y0 in np.arange(bad[:, 1].min(), bad[:, 1].max() + r.band, r.band):
            for z0 in np.arange(bad[:, 2].min(), bad[:, 2].max() + min(zb, 1e6), min(zb, 1e6)):
                sel = bad[(bad[:, 1] >= y0) & (bad[:, 1] < y0 + r.band) & (bad[:, 2] >= z0) & (bad[:, 2] < z0 + zb)]
                if len(sel):                                    # every unreachable sample is inside a box (+ one step)
                    boxes.append(Box(sel.min(0) - r.step, sel.max(0) + r.step, f"reach {arm} {k}"))
                    k += 1
    cache.parent.mkdir(parents=True, exist_ok=True)
    cache.write_text(json.dumps({"key": digest, "safe_fraction": frac,
                                 "boxes": [[b.lo.tolist(), b.hi.tolist(), b.name] for b in boxes]}))
    return boxes, frac

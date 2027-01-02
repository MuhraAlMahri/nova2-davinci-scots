"""
The instruments' whole chains for the joint (online) planner: coop.shaft_keepout (user 2026-12-28: "make sure shafts
are also checked against obstacles and against the shaft of the other robot").

A chain is the tool (the blade / the jaws: tip -> yaw joint), then the wrist link and the shaft up to the housing end.
With the rcm and the wrist straight it is the line from the tip back through the arm's port (tools.pivot_chain_length
long), so it is a function of the tip alone; with a held blade (wax_layers' knife) it is the tip plus the constant
offsets of tools.bodies. Every part is a capsule of the shaft radius.

Each arm alone (a function of its tip: an avoid set of its OWN reach table, SCOTS's way, and a filter on its moves):
    setup obstacles (camera pole, camera, load-cell plate, upright rods): the whole chain >= monitors.
        obstacle_min_distance (10 mm, the tools' distance to obstacles)
    work pieces (tube_cut: the silicone block, and for the knife the tube; wax_layers: the stand): the wrist and shaft (not the tool, which
        works in them) >= coop.work_min_distance (user 2026-12-29: 2 mm for now, for the error between the computed
        and the real instrument; the tools come within 3.5 - 4.4 mm while they work, so 5 mm does not fit)
The two arms together (a function of both tips: a filter on the joint pairs): the two chains' surfaces >=
tools.threshold (the tools' distance, as the relative controller's; there with each chain at its nominal pose, here
exact).

The instrument HOUSING (2027-01-01, user: "account for [the housing] to not collide with ... the camera pole"; the
measured stepped box, housing.py) is also a function of the tip: its end is the chain's end and frame {1} is the held
rotation turned with the shaft (housing.pivot_R, as the pivot IK). `housing_gap` gives its surface's distance to the
same setup obstacles (camera pole, camera, plate, rods) and its lever: a housing point pivots about the port, so it
moves up to (its distance to the port / the tip's) times the tip's motion (~2 - 5 x; 1 for a held tool). The planner
keeps it >= monitors.obstacle_min_distance as the chain (chain_avoid, the move filter) with the lever in the margins.
Before, it was measured only (the monitors' housing cases).
"""

import numpy as np

from . import tools
from .geometry import camera_box, obstacles, platform_boxes, wax_stand

ARMS = ("right", "left")


class Chains:
    def __init__(self, cfg, arms):
        """arms: {arm: Arm} (nova2scots.arm)."""
        self.cfg = cfg
        self.r = float(cfg.instrument.shaft_radius)
        self.kind, self.port, self.e, self.L, self.offs, self.c_end = {}, {}, {}, {}, {}, {}
        # (2026-12-31, tube_cut_free_end: the flat blade after the wrist turn) a HELD blade is kept off the tube too
        # (blade_tube_gap), so SCOTS takes it under the tube's hanging end by itself
        self.blade = {a: arms[a].pivot is not None and arms[a].pivot.blade_R is not None for a in ARMS}
        rc = ((cfg.get("rcm") or {}).get("arms") or {}) if (cfg.get("rcm") or {}).get("enabled") else {}
        for a in ARMS:
            A = arms[a]
            if A.pivot is not None and A.pivot.blade_R is None and a in rc:
                self.kind[a] = "port"
                self.port[a] = np.asarray(rc[a]["port"], float)
                self.e[a] = float(A.geo.e)
                self.L[a] = float(tools.pivot_chain_length(cfg, a))
            else:
                self.kind[a] = "offsets"
                self.offs[a] = tools.bodies(cfg)[0][a]          # housing end, wrist, yaw joint, tip (from the tip)
                if A.pivot is not None and a in rc:             # (a held blade: the shaft still pivots about the port,
                    self.port[a] = np.asarray(rc[a]["port"], float)     # the housing with it: housing_gap)
            self.c_end[a] = float(A.geo.c) - float(cfg.instrument.housing.z[1])  # wrist point to the housing end
        t = cfg.task.camera_pole
        self.caps = [("pole", np.array([*t.center_xy, t.z[0]], float), np.array([*t.center_xy, t.z[1]], float),
                      float(t.radius))]
        self.caps += [(o["name"], o["seg"][0], o["seg"][1], float(o["radius"])) for o in obstacles(cfg)]
        self.boxes = [camera_box(cfg)] + list(platform_boxes(cfg))
        self.setup_min = float(cfg.monitors.get("obstacle_min_distance", 0.0))
        self.work_min = 0.0         # (set by the planner from coop.work_min_distance)
        self.work_boxes, self.work_caps = [], []
        st = wax_stand(cfg)
        if st is not None:
            self.work_boxes.append(st)
        self.tool_min = float(tools.threshold(cfg))
        from . import housing
        self.h_local = housing._local(cfg)          # (K, 3) housing surface points, frame {1}, origin at its end
        self.h_R = housing.held_R(cfg)              # {arm: world rotation of frame {1}, the held tool orientation}
        # (the shaft may pass up to rcm.lateral_max off the port, the specification: the shaft then turns about the
        # tip by l / |tip - port| and a housing point moves up to l (lever + 1); taken off the housing's gap)
        # (rcm.housing_allowance, mm: that offset; default the specification's lateral_max)
        rc_ = cfg.get("rcm") or {}
        self.h_allow = float(rc_.get("housing_allowance", rc_.get("lateral_max", 0.0))) if rc_.get("enabled") else 0.0

    def add_block(self, lo, hi, tube=None, tube_arm=None):
        """tube_cut: the silicone block (both arms) and the tube ((end, end, radius); only for tube_arm, the knife: the
        gripper holds it, its wrist ~3 mm over it) as work pieces."""
        from .geometry import Box
        self.work_boxes.append(Box(lo, hi, "silicone block"))
        if tube is not None:
            self.work_caps.append(("tube", tube[0], tube[1], float(tube[2]), tube_arm))

    def segments(self, a, X):
        """[(P0 (N, 3), P1 (N, 3), part)] of arm a's chain at tips X (N, 3) world mm; part: tool or shaft."""
        X = np.atleast_2d(np.asarray(X, float))
        if self.kind[a] == "port":
            u = self.port[a] - X
            u = u / np.maximum(np.linalg.norm(u, axis=1, keepdims=True), 1e-9)
            yaw = X + u * self.e[a]
            return [(X, yaw, "tool"), (yaw, X + u * self.L[a], "shaft")]
        h, w, y, t = self.offs[a]
        return [(X + t, X + y, "tool"), (X + y, X + w, "shaft"), (X + w, X + h, "shaft")]

    def obstacle_gap(self, a, X, n=48):
        """(setup gap, work gap) per tip: the chain's surface distance to the setup obstacles (whole chain) and to
        the work pieces (wrist and shaft only), mm."""
        X = np.atleast_2d(np.asarray(X, float))
        setup = np.full(len(X), np.inf)
        work = np.full(len(X), np.inf)
        t = np.linspace(0.0, 1.0, n)
        for P0, P1, part in self.segments(a, X):
            S = P0[:, None, :] + (P1 - P0)[:, None, :] * t[None, :, None]          # (N, n, 3) samples
            for _, c0, c1, rad in self.caps:
                setup = np.minimum(setup, _pt_seg(S, c0, c1).min(1) - rad)
            for b in self.boxes:
                setup = np.minimum(setup, b.distance(S).min(1))
            if part == "shaft":
                for _, c0, c1, rad, only in self.work_caps:
                    if only is None or only == a:
                        work = np.minimum(work, _pt_seg(S, c0, c1).min(1) - rad)
                for b in self.work_boxes:
                    work = np.minimum(work, b.distance(S).min(1))
        # (samples every |segment| / (n - 1): the shaft's ~270 mm in ~6 mm steps; a sample is at most 3 mm from the
        # nearest point along it, a capsule surface ~ r^2 / 2 R closer there: small against the shaft's 4 mm radius)
        return setup - self.r, work - self.r

    def housing_gap(self, a, X, chunk=1500):
        """(setup gap (N,), lever (N,)) of arm a's housing at tips X (N, 3) world mm: its surface's distance to the
        setup obstacles (mm), and how far a housing point moves per mm of tip motion (its farthest point's distance
        to the port over the tip's: it pivots about the port; 1 for a held tool, which only translates)."""
        X = np.atleast_2d(np.asarray(X, float))
        gap, lever = np.full(len(X), np.inf), np.ones(len(X))
        Rh = self.h_R[a]
        for i in range(0, len(X), chunk):
            x = X[i:i + chunk]
            pivot = a in self.port
            if pivot:
                # the shaft's axis through the port: from the tip (wrist straight) or from the wrist point (a held
                # blade: the tip is off the axis; the wrist point ~ the tip + its nominal offset, the blade's world
                # orientation is held)
                w = x if self.kind[a] == "port" else x + self.offs[a][1]
                u = self.port[a] - w
                n = np.maximum(np.linalg.norm(u, axis=1), 1e-9)
                u = u / n[:, None]
                end = x + u * self.L[a] if self.kind[a] == "port" else w + u * self.c_end[a]
                R = _rot_to(Rh[:, 2], -u) @ Rh          # (housing.pivot_R: z1 turned to the shaft, housing -> tip)
            else:
                end = x + self.offs[a][0]
                R = np.broadcast_to(Rh, (len(x), 3, 3))
            P = end[:, None, :] + np.einsum("nij,kj->nki", R, self.h_local)     # (n, K, 3) surface points
            g = np.full(len(x), np.inf)
            for _, c0, c1, rad in self.caps:
                g = np.minimum(g, _pt_seg(P, c0, c1).min(1) - rad)
            for b in self.boxes:
                g = np.minimum(g, b.distance(P).min(1))
            gap[i:i + chunk] = g
            if pivot:
                lever[i:i + chunk] = np.linalg.norm(P - self.port[a], axis=2).max(1) / n
        return gap, lever

    def housing_margin(self, a, X):
        """(gap (N,), lever (N,)): arm a's housing gap to the setup at tips X with the port allowance taken off (the
        worst sideways shaft offset the rcm specification allows), and its lever."""
        g, lv = self.housing_gap(a, X)
        if a in self.port:
            g = g - self.h_allow * (lv + 1.0)
        return g, lv

    def obstacle_ok(self, a, X, more=0.0):
        """Arm a's chain clear of the setup and the work pieces at tips X (more: extra mm on both, the cells)."""
        s, w = self.obstacle_gap(a, X)
        return (s >= self.setup_min + more) & (w >= self.work_min + more) & (self.blade_tube_gap(a, X) >= 0.0)

    BLADE_HALF = 0.5        # mm, half the blade's thickness (a held flat blade passes 2 mm under the tube)

    def blade_tube_gap(self, a, X, n=10):
        """A held blade (self.blade) to the tube (tube_cut: the knife's work cap), surface to surface, per tip X, mm;
        inf for every other tool. The blade cuts under the tube: no cell margin on this one."""
        X = np.atleast_2d(np.asarray(X, float))
        out = np.full(len(X), np.inf)
        if not self.blade.get(a):
            return out
        tubes = [(c0, c1, rad) for name, c0, c1, rad, only in self.work_caps if name == "tube" and only in (None, a)]
        if not tubes:
            return out
        P0, P1, _ = self.segments(a, X)[0]                                          # the tool: tip -> yaw joint
        t = np.linspace(0.0, 1.0, n)
        S = P0[:, None, :] + (P1 - P0)[:, None, :] * t[None, :, None]
        for c0, c1, rad in tubes:
            out = np.minimum(out, _pt_seg(S, c0, c1).min(1) - rad - self.BLADE_HALF)
        return out

    def pair_gap(self, XR, XL):
        """Surface distance between the two chains for each pair (XR[i], XL[i]): (n,) mm."""
        SR = self.segments("right", XR)
        SL = self.segments("left", XL)
        out = np.full(len(np.atleast_2d(XR)), np.inf)
        for A0, A1, _ in SR:
            for B0, B1, _ in SL:
                out = np.minimum(out, _seg_seg(A0, A1, B0, B1))
        return out - 2.0 * self.r


def _rot_to(a, B):
    """(N, 3, 3) smallest rotations taking unit vector a to each unit row of B (rcm._rot_between, vectorized; B
    never opposite to a here: the shaft turns a few tens of degrees)."""
    v = np.cross(a, B)
    c = B @ a
    K = np.zeros((len(B), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 2] = -v[:, 2], v[:, 1], -v[:, 0]
    K[:, 1, 0], K[:, 2, 0], K[:, 2, 1] = v[:, 2], -v[:, 1], v[:, 0]
    return np.eye(3) + K + (K @ K) / (1.0 + c)[:, None, None]


def _pt_seg(S, c0, c1):
    """Distance of points S (..., 3) to the segment c0-c1."""
    ab = c1 - c0
    t = np.clip(((S - c0) @ ab) / max(float(ab @ ab), 1e-12), 0.0, 1.0)
    return np.linalg.norm(S - (c0 + t[..., None] * ab), axis=-1)


def _seg_seg(P1, Q1, P2, Q2):
    """Exact distance between segments P1[i]-Q1[i] and P2[i]-Q2[i] (broadcast; Ericson 5.1.9, vectorized)."""
    d1, d2 = Q1 - P1, Q2 - P2
    r = P1 - P2
    a = np.sum(d1 * d1, -1)
    e = np.sum(d2 * d2, -1)
    f = np.sum(d2 * r, -1)
    c = np.sum(d1 * r, -1)
    b = np.sum(d1 * d2, -1)
    a, e = np.broadcast_to(a, f.shape), np.broadcast_to(e, f.shape)
    den = a * e - b * b
    s = np.where(den > 1e-12, np.clip((b * f - c * e) / np.where(den > 1e-12, den, 1.0), 0.0, 1.0), 0.0)
    t = (b * s + f) / np.maximum(e, 1e-12)
    lo, hi = t < 0.0, t > 1.0
    s = np.where(lo, np.clip(-c / np.maximum(a, 1e-12), 0.0, 1.0), np.where(hi, np.clip((b - c) / np.maximum(a, 1e-12), 0.0, 1.0), s))
    t = np.clip(t, 0.0, 1.0)
    C1 = P1 + d1 * s[..., None]
    C2 = P2 + d2 * t[..., None]
    return np.linalg.norm(C1 - C2, axis=-1)

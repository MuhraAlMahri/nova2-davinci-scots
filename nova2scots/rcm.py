"""
Remote centre of motion (RCM): one fixed pivot point in space per instrument, the insertion point in the body (the
port). The shaft may slide in and out through it and turn about it; it may NOT move sideways there. The SCOTS
specification keeps the shaft's sideways translation at the pivot within rcm.lateral_max (5 mm).

Kinematics (pivoting, not a fixed tool orientation). With the wrist straight the tip lies on the shaft axis. For a tip
position p and a pivot point c the shaft direction is

    d(p, c) = (p - c) / |p - c|

and the flange orientation is the held one turned by the smallest rotation that takes the held shaft direction d0 to
d (no roll about the shaft). `Pivot.ik` puts the tip at p with the shaft through c. The arm commands c = port + l,
where l (2 numbers, mm) is the shaft's sideways offset from the port, in the plane through the port normal to d0.
`Pivot.lateral(q)` measures l from the joints: where the shaft axis crosses that plane, minus the port.

The specification (class Lateral): state l in R^2 per arm,

    l+ = l + delta v + delta w,   |w_i| <= lateral.w_max
    safe set: |l| <= lateral_max - allowance

v is the commanded sideways velocity of the pivot (the arm's correction), w the arm's tracking error at the port. A
cell counts as safe only if its whole box is inside the disc. Both arms are in one specification, x = [l1, l2,
robot_id], as the main tasks' common specification.

The tip's own specification is the main tasks' one, unchanged (workspace, keep-outs, depth limit, speed zones): the
tip is free to go in, out and around by pivoting. Only its REACH keep-outs are recomputed, because they depend on the
tool orientation: `reach_boxes` sweeps the workspace as arm.reach_keepouts does, with the shaft through the port.
The tip and l have independent dynamics (the tip moves the same whatever l is, and l does not depend on the tip), so
the tip controller and the lateral controller together are a safety controller of the joint state.

Held blade (task_setups/wax_layers, user 2026-12-18: "only the orientation of the wrist makes the knife horizontal,
keep RCM"): with rcm.arms.<arm>.blade = {x4: [..], z4: [..]} (world unit vectors of the tip frame {4}) the shaft still
pivots about the port, and the instrument wrist (roll, pitch, yaw) turns with it so that the tip frame keeps that ONE
world orientation. The tip is then off the shaft axis: `Pivot.ik` finds the wrist point w (frame {2}, on the axis) with
tip = w + d z3 + e z4 (z4 fixed, z3 from the wrist angles, a fixed-point iteration), and `Pivot.wrist(q)` gives the
wrist angles for joints q. A tip whose wrist angles are outside instrument.wrist_limits_deg has no solution (so the
reach sweep boxes it).

Config (task_setups/rcm/params_rcm.yaml):

    rcm:
      enabled: true
      lateral_max: 5.0            # mm, largest sideways translation of the shaft at the pivot
      allowance: 0.0              # mm, taken off lateral_max (error of the measured shaft line and port)
      lateral: {eta: 0.25, u_max: 10.0, eta_u: 2.5, w_max: 8.0}
      arms:
        right: {port: [x, y, z]}  # WORLD mm, the fixed pivot point
        left:  {port: [x, y, z]}
"""

from dataclasses import dataclass, field

import numpy as np


def enabled(cfg):
    return bool((cfg.get("rcm") or {}).get("enabled"))


def _rot_between(a, b):
    """Smallest rotation taking unit vector a to unit vector b."""
    v, c = np.cross(a, b), float(np.dot(a, b))
    s = np.linalg.norm(v)
    if s < 1e-12:
        if c > 0:
            return np.eye(3)
        p = np.cross(a, [1.0, 0.0, 0.0] if abs(a[0]) < 0.9 else [0.0, 1.0, 0.0])
        p /= np.linalg.norm(p)
        return 2.0 * np.outer(p, p) - np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * ((1.0 - c) / s ** 2)


def _middle(values, limit, keep_below):
    """A threshold that selects exactly the values on the kept side of `limit`, placed midway between the nearest
    values on either side (so float32 arithmetic on the GPU and float64 numpy select the same cells)."""
    below, above = values[values <= limit], values[values > limit]
    if keep_below:
        if not below.size:
            return limit - 1.0
        return 0.5 * (below.max() + (above.min() if above.size else below.max() + 1.0))
    if not above.size:
        return limit + 1.0
    return 0.5 * (above.min() + (below.max() if below.size else above.min() - 1.0))


REACH_VERSION = 3    # 3: edges walked in sub-steps
_REACH_MEMO = {}
_TURNED = {}          # arm -> blade orientation (or None: straight) set by a mid-run wrist turn (set_blade)


def set_blade(arm, R):
    """(2026-12-31, tube_cut_free_end: the knife turns flat mid-run) every pivot of `arm` in this process holds blade
    orientation R from now on (None: straight wrist); clear_blade() returns each to its own."""
    _TURNED[arm] = None if R is None else np.asarray(R, float).copy()


def clear_blade(arm=None):
    if arm is None:
        _TURNED.clear()
    else:
        _TURNED.pop(arm, None)


_NODES = {}           # (arm, port, d0) -> (points, joints) of the reach sweep, for IK seeds
MAX_JOINT_STEP_DEG = 12.0    # largest joint change over one sub-step (a quarter of the reach step, 2.5 mm)
SUBSTEPS = 4


@dataclass
class Pivot:
    arm: str
    port: np.ndarray             # the fixed pivot point, planning frame (world-aligned, origin at the arm base), mm
    d0: np.ndarray               # held shaft direction (housing -> tip), planning frame: normal of the lateral plane
    e1: np.ndarray               # basis of the lateral plane
    e2: np.ndarray
    lateral_max: float
    allowance: float
    arm_model: object = field(default=None, repr=False)
    reach_nodes: tuple = field(default=None, repr=False)
    blade_fixed: np.ndarray = None   # held tip-frame {4} orientation (planning frame), or None: straight wrist

    @property
    def blade_R(self):
        """The held blade orientation now: this pivot's own (rcm.arms.<arm>.blade), unless the run has turned the wrist
        (set_blade: a task's mid-run wrist turn, nova2scots/turn.py), then the turned one for every pivot of that arm."""
        return _TURNED[self.arm] if self.arm in _TURNED else self.blade_fixed

    def frame1_R(self, s):
        """Planning-frame rotation of the instrument frame {1} with the shaft along unit direction s (as ik turns it)."""
        from . import instrument as ins
        A = self.arm_model
        Rf = A.R_yaw.T @ _rot_between(self.d0, s) @ A.R_yaw @ A.R_flange
        return A.R_yaw @ Rf @ ins.T01(self.arm, A.geo)[:3, :3]

    def wrist_from_R1(self, R1):
        """(roll, pitch, yaw) rad that turn frame {1} (rotation R1) to the held blade frame: R1^T Rb = Rz Rx Ry."""
        M = R1.T @ self.blade_R
        return np.array([np.arctan2(-M[0, 1], M[1, 1]), np.arcsin(np.clip(M[2, 1], -1.0, 1.0)),
                         np.arctan2(-M[2, 0], M[2, 2])])

    def wrist(self, q):
        """Wrist angles (rad) of joints q: the held blade's, or straight."""
        if self.blade_R is None:
            return np.zeros(3)
        from . import instrument as ins
        from .vendor import kinematics as kin
        A = self.arm_model
        return self.wrist_from_R1(A.R_yaw @ (kin.flange_pose(q) @ ins.T01(self.arm, A.geo))[:3, :3])

    def wrist_ok(self, theta):
        lim = np.radians(np.asarray([self.arm_model.cfg.instrument.wrist_limits_deg[k] for k in ("roll", "pitch", "yaw")],
                                    float))
        lim[0] /= 2.0                                            # roll: the range, centred on straight
        return bool(np.all(np.abs(theta) <= lim))

    def straight_tip(self, tip, lateral=(0.0, 0.0)):
        """Held blade: (the point a STRAIGHT wrist's tip would have on the same shaft, the wrist angles), or None."""
        from . import instrument as ins
        g = self.arm_model.geo
        c, p, z4 = self.pivot_point(lateral), np.asarray(tip, float), self.blade_R[:, 2]
        w = p - (g.d + g.e) * z4
        for _ in range(40):
            n = np.linalg.norm(w - c)
            if n < 1e-6:
                return None
            s = (w - c) / n
            th = self.wrist_from_R1(self.frame1_R(s))
            R3 = self.frame1_R(s) @ ins.T12(th[0], g)[:3, :3] @ ins.T23(th[1], g)[:3, :3]
            w_new = p - g.e * z4 - g.d * R3[:, 2]
            done = np.linalg.norm(w_new - w) < 1e-7
            w = w_new
            if done:
                break
        else:
            return None
        if not self.wrist_ok(th):
            return None
        return w + (g.d + g.e) * (w - c) / np.linalg.norm(w - c), th

    def pivot_point(self, lateral=(0.0, 0.0)):
        return self.port + lateral[0] * self.e1 + lateral[1] * self.e2

    def ik(self, tip, seed, lateral=(0.0, 0.0), R_flange=None):
        """Joints with the tip at `tip` (planning frame) and the shaft through port + lateral, or None. R_flange: another
        held orientation (shaft_roll_deg: the turn is reached step by step, see axis_seed)."""
        from .vendor import kinematics as kin
        A = self.arm_model
        R_held = A.R_flange if R_flange is None else R_flange
        if self.blade_R is not None:                           # held blade: solve for the straight-wrist equivalent
            st = self.straight_tip(tip, lateral)
            if st is None:
                return None
            tip = st[0]
        d = np.asarray(tip, float) - self.pivot_point(lateral)
        n = np.linalg.norm(d)
        if n < 1e-6:
            return None                                        # the tip AT the pivot: no shaft direction
        R = A.R_yaw.T @ _rot_between(self.d0, d / n) @ A.R_yaw @ R_held        # held orientation, shaft turned d0 -> d
        T_tcp = A.T_straight
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R @ T_tcp[:3, :3], A.R_yaw.T @ np.asarray(tip, float)
        return kin.ik(T, seed, tcp=T_tcp)

    def axis_seed(self, tip):
        """IK at `tip` from the start joints; with arms.<arm>.shaft_roll_deg the instrument is turned there in 5 deg
        steps from the unturned orientation, each solved from the last (the same arm configuration family)."""
        from .arm import _axis_rotation
        A = self.arm_model
        if not A.shaft_roll:
            return self.ik(tip, A.q_start)
        q = self.ik(tip, A.q_start, R_flange=A.R_flange_unrolled)
        for r in np.linspace(0.0, A.shaft_roll, int(np.ceil(abs(A.shaft_roll) / 5.0)) + 1)[1:]:
            if q is None:
                return None
            q = self.ik(tip, q, R_flange=A.R_flange_unrolled @ _axis_rotation(A.T_straight[:3, 2], r))
        return q

    def shaft_line(self, q):
        """(point on the shaft axis, unit direction housing -> tip) of joints q, planning frame (straight wrist)."""
        from . import instrument as ins
        from .vendor import kinematics as kin
        A = self.arm_model
        T1 = kin.flange_pose(q) @ ins.T01(self.arm, A.geo)
        return A.R_yaw @ T1[:3, 3], A.R_yaw @ T1[:3, 2]

    def lateral(self, q):
        """Sideways offset l (2,) of the shaft at the pivot, measured from the joints: where the shaft axis crosses
        the plane through the port normal to d0, minus the port. The quantity the specification keeps within 5 mm."""
        o, d = self.shaft_line(q)
        s = float(np.dot(self.port - o, self.d0) / np.dot(d, self.d0))
        x = o + s * d - self.port
        return np.array([x @ self.e1, x @ self.e2])

    def reach_boxes(self, cfg, workspace):
        """Keep-out boxes (planning frame) where the arm cannot hold the tip with the shaft through the port.
        The workspace is sampled every cfg.reach.step mm (as arm.reach_keepouts does for the held orientation). A
        sample is reachable when it is connected to the port axis through reachable neighbours: starting on the axis,
        each sample is solved from an adjacent reachable sample's joints and must have an IK solution inside the
        joint-3 / joint-5 / conditioning limits (cfg.reach), reached from that neighbour in SUBSTEPS sub-steps with at
        most MAX_JOINT_STEP_DEG of joint change each (one continuous motion, no jump to another arm configuration). Every other sample is boxed,
        grown by one step. Returns (boxes, reachable fraction); self.reach_nodes = (points, joints) of the reachable
        samples. Cached in results/cache/rcm_reach_<arm>_<hash>.json."""
        import hashlib
        import json
        from collections import deque
        from .config import ROOT
        from .geometry import Box
        A, step = self.arm_model, float(cfg.reach.step)
        lo, hi = workspace.lo, workspace.hi
        key = json.dumps([REACH_VERSION, self.port.round(6).tolist(), self.d0.round(9).tolist(), lo.tolist(), hi.tolist(), MAX_JOINT_STEP_DEG,
                          None if self.blade_R is None else self.blade_R.round(9).tolist(),
                          dict(cfg.reach), dict(cfg.instrument), cfg.arms[self.arm]], sort_keys=True, default=str)
        cache = ROOT / "results" / "cache" / f"rcm_reach_{self.arm}_{hashlib.sha1(key.encode()).hexdigest()[:12]}.json"
        if cache in _REACH_MEMO:
            boxes, frac, self.reach_nodes = _REACH_MEMO[cache]
            _NODES[self._key()] = self.reach_nodes
            return list(boxes), frac
        if cache.exists():
            data = json.loads(cache.read_text())
            self.reach_nodes = (np.array(data["points"]).reshape(-1, 3), np.array(data["joints"]).reshape(-1, 6))
            boxes = [Box(b[0], b[1], "pivot reach") for b in data["boxes"]]
            _REACH_MEMO[cache] = (boxes, data["fraction"], self.reach_nodes)
            _NODES[self._key()] = self.reach_nodes
            return list(boxes), data["fraction"]
        xs, ys, zs = (np.arange(lo[i], hi[i] + 1e-6, step) for i in range(3))
        shape = (len(xs), len(ys), len(zs))
        point = lambda k: np.array([xs[k[0]], ys[k[1]], zs[k[2]]])          # noqa: E731
        Q = {}
        # start: the sample nearest the port axis (below the port), solved from a pose on the axis
        grid = np.array([[i, j, k] for i in range(shape[0]) for j in range(shape[1]) for k in range(shape[2])])
        pts = np.array([point(k) for k in grid])
        v = pts - self.port
        t = v @ self.d0
        off = np.linalg.norm(v - t[:, None] * self.d0, axis=1)
        queue = deque()
        for i in np.argsort(off + 1e3 * (t < 30.0))[:50]:                     # try the samples nearest the axis as starts
            q = self.axis_seed(self.port + t[i] * self.d0)
            q = None if q is None else self.ik(pts[i], q)
            if q is not None and A.singularity_ok(q):
                Q[tuple(grid[i])] = q
                queue.append(tuple(grid[i]))
                break
        nb = [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) != (0, 0, 0)]
        nb.sort(key=lambda d: abs(d[0]) + abs(d[1]) + abs(d[2]))
        while queue:
            k = queue.popleft()
            for d in nb:
                n = (k[0] + d[0], k[1] + d[1], k[2] + d[2])
                if n in Q or min(n) < 0 or any(n[i] >= shape[i] for i in range(3)):
                    continue
                q, a0, b0 = Q[k], point(k), point(n)
                for f in np.linspace(0.25, 1.0, SUBSTEPS):          # walk the edge in sub-steps (continuous motion)
                    q_prev = q
                    q = self.ik(a0 + f * (b0 - a0), q_prev)
                    if q is None or np.max(np.abs(q - q_prev)) > MAX_JOINT_STEP_DEG:
                        q = None
                        break
                if q is not None and A.singularity_ok(q) and np.linalg.norm(self.lateral(q)) < 0.01:
                    Q[n] = q
                    queue.append(n)
        boxes = []
        for iz, z in enumerate(zs):                               # runs of unreachable samples along x -> one box each
            for iy, y in enumerate(ys):
                ix = 0
                while ix < len(xs):
                    if (ix, iy, iz) in Q:
                        ix += 1
                        continue
                    j = ix
                    while j + 1 < len(xs) and (j + 1, iy, iz) not in Q:
                        j += 1
                    boxes.append([[xs[ix] - step, y - step, z - step], [xs[j] + step, y + step, z + step]])
                    ix = j + 1
        keys = list(Q)
        self.reach_nodes = (np.array([point(k) for k in keys]).reshape(-1, 3), np.array([Q[k] for k in keys]).reshape(-1, 6))
        frac = len(Q) / float(np.prod(shape))
        cache.parent.mkdir(parents=True, exist_ok=True)
        cache.write_text(json.dumps({"boxes": boxes, "fraction": frac, "points": self.reach_nodes[0].tolist(),
                                     "joints": self.reach_nodes[1].tolist()}))
        out = [Box(b[0], b[1], "pivot reach") for b in boxes]
        _REACH_MEMO[cache] = (out, frac, self.reach_nodes)
        _NODES[self._key()] = self.reach_nodes
        return list(out), frac

    def seed_near(self, p):
        """Joints of the reachable sample nearest p (from the reach sweep of this pivot, in this process), or None."""
        nodes = _NODES.get(self._key()) if self.arm in _TURNED else (self.reach_nodes or _NODES.get(self._key()))
        if nodes is None and self.arm_model is not None and self.arm not in _TURNED:   # not swept here yet: load / run it
            from .geometry import build_arm_world
            build_arm_world(self.arm_model.cfg, self.arm)
            nodes = _NODES.get(self._key())
        if nodes is None or not len(nodes[0]):
            return None
        P, Qs = nodes
        return Qs[int(np.argmin(np.linalg.norm(P - np.asarray(p, float), axis=1)))]

    def _key(self):
        return (self.arm, tuple(np.round(self.port, 4)), tuple(np.round(self.d0, 6)),
                None if self.blade_R is None else tuple(np.round(self.blade_R, 6).ravel()),
                None if self.arm_model is None else tuple(np.round(self.arm_model.R_flange, 6).ravel()))   # (shaft roll)


def for_arm(cfg, arm):
    """The pivot of one arm (its arm model's), planning frame."""
    from .arm import Arm
    return Arm(cfg, arm).pivot


def pivot_for(cfg, A):
    """The pivot of arm model A from cfg.rcm.arms.<arm>.port (world mm), in its planning frame. Straight wrist only."""
    from .geometry import arm_offset
    r = cfg.rcm
    arm = A.name
    if np.any(np.abs(A.theta_held[1:]) > 1e-9):          # (a roll alone keeps the tip on the axis: 2026-12-31,
        raise ValueError(f"rcm: {arm} wrist must be straight (the tip on the shaft axis)")   # arms.<arm>.shaft_roll_deg)
    d0 = A.R_yaw @ A.R_flange @ A.T_straight[:3, 2]                      # tip z = shaft axis with a straight wrist
    d0 /= np.linalg.norm(d0)
    e1 = np.cross(d0, [0.0, 0.0, 1.0])
    e1 = e1 / np.linalg.norm(e1) if np.linalg.norm(e1) > 1e-6 else np.array([1.0, 0.0, 0.0])
    port = np.asarray(r.arms[arm].port, float) + arm_offset(cfg, arm)
    blade = r.arms[arm].get("blade")
    Rb = None
    if blade:                                                            # held blade frame (world = planning axes)
        x4, z4 = (np.asarray(blade[k], float) / np.linalg.norm(blade[k]) for k in ("x4", "z4"))
        if abs(float(x4 @ z4)) > 1e-6:
            raise ValueError(f"rcm: {arm} blade x4 and z4 must be perpendicular")
        Rb = np.column_stack([x4, np.cross(z4, x4), z4])
    return Pivot(arm, port, d0, e1, np.cross(d0, e1), float(r.lateral_max), float(r.get("allowance", 0.0)), A,
                 blade_fixed=Rb)


# -------------------------------------------------------------------- the specification: lateral offset at the pivot
class Lateral:
    """l in R^2 (skin plane, mm); l+ = l + delta v + delta w, |w_i| <= w_max; safe: |l| <= lateral_max - allowance."""

    def __init__(self, cfg):
        r, L = cfg.rcm, cfg.rcm.lateral
        self.radius = float(r.lateral_max) - float(r.get("allowance", 0.0))
        self.eta, self.u_max, self.eta_u = float(L.eta), float(L.u_max), float(L.eta_u)
        self.w_max = float(L.get("w_max", cfg.model.w_max))
        self.delta = float(cfg.timing.delta)
        k = int(np.floor(self.radius / self.eta + 1e-9))
        self.k = k                                              # cells -k..k per axis, centres k * eta
        ax = np.arange(-k, k + 1) * self.eta
        self.n = len(ax)
        X, Y = np.meshgrid(ax, ax, indexing="ij")
        self.centers = np.stack([X.ravel(order="F"), Y.ravel(order="F")], axis=1)
        ua = np.arange(-self.u_max, self.u_max + 1e-9, self.eta_u)
        U, V = np.meshgrid(ua, ua, indexing="ij")
        self.inputs = np.stack([U.ravel(order="F"), V.ravel(order="F")], axis=1)
        half_diag = self.eta / np.sqrt(2.0)
        norms = np.linalg.norm(self.centers, axis=1)
        self.r2_max = _middle(norms ** 2, (self.radius - half_diag) ** 2, keep_below=True)
        self.inside = norms ** 2 <= self.r2_max

    def cell(self, l):
        """Flat cell index of offset l (2,), or None outside the grid."""
        l = np.asarray(l, float)
        if not np.all(np.isfinite(l)):
            return None
        k = np.floor(l / self.eta + 0.5).astype(int) + self.k
        if np.any(k < 0) or np.any(k >= self.n):
            return None
        return int(k[0] + self.n * k[1])

    def filter(self, allowed, l, v_nominal):
        """The certified sideways velocity nearest v_nominal at offset l (the safety filter), or None (no certificate)."""
        c = self.cell(l)
        if c is None or not allowed[c].any():
            return None
        cand = self.inputs[allowed[c]]
        return cand[int(np.argmin(np.linalg.norm(cand - np.asarray(v_nominal, float), axis=1)))]

    def synthesize(self, max_iter=1000):
        """Maximal safety controller (numpy). Returns (allowed[cell, input], domain[cell], iterations)."""
        n, eta = self.n, self.eta
        rr = eta / 2.0 + self.delta * self.w_max
        post = self.centers[:, None, :] + self.delta * self.inputs[None, :, :]
        lo = np.floor((post - rr) / eta + 0.5 + self.k).astype(int)       # covered cell index range per axis
        hi = np.floor((post + rr) / eta + 0.5 + self.k).astype(int)
        inside_grid = np.all((lo >= 0) & (hi <= n - 1), axis=2)
        lo, hi = np.clip(lo, 0, n - 1), np.clip(hi, 0, n - 1)
        Z = self.inside.copy()
        for it in range(1, max_iter + 1):
            G = Z.reshape(n, n, order="F").astype(np.int32)
            S = np.zeros((n + 1, n + 1), np.int32)
            S[1:, 1:] = G.cumsum(0).cumsum(1)
            a0, a1, b0, b1 = lo[..., 0], lo[..., 1], hi[..., 0] + 1, hi[..., 1] + 1
            count = S[b0, b1] - S[a0, b1] - S[b0, a1] + S[a0, a1]
            allowed = inside_grid & (count == (b0 - a0) * (b1 - a1)) & Z[:, None]
            Z_new = allowed.any(axis=1)
            if np.array_equal(Z_new, Z):
                return allowed, Z, it
            Z = Z_new
        raise RuntimeError("lateral safety fixed point did not converge")

    def common_spec(self, project, header_path):
        """pFaces specification of both arms' lateral offsets: x = [l1, l2, robot_id] (local frame: l + k eta)."""
        e, k, dt, w, L = self.eta, self.k, self.delta, self.w_max, "f"
        ub = 2 * k * e + e * 1e-3
        return f"""# generated by nova2scots.rcm: COMMON lateral specification of both arms (shaft offset at the port)
# x = [l1 + {k * e:g}, l2 + {k * e:g}, robot_id] mm; safe: |l| <= {self.radius:g} mm (the disc is applied in {header_path})
project_name = "{project}";
synthesis_pack = "off";
extra_include_file = "{header_path}";
after_oars_callback = "true";
data = "raw";
save_transitions = "false";
save_controller = "true";
implement = "no";
samplingperiod = "{dt:.6f}";
states{{ dim = "3"; eta = "{e:.6f},{e:.6f},1.000000"; lb = "0.000000,0.000000,0.000000"; ub = "{ub:.6f},{ub:.6f},1.001000"; err = "0,0,0"; }}
inputs{{ dim = "2"; eta = "{self.eta_u:.6f},{self.eta_u:.6f}"; lb = "{-self.u_max:.6f},{-self.u_max:.6f}"; ub = "{self.u_max:.6f},{self.u_max:.6f}"; err = "0,0"; }}
post{{ useode = "false"; xx1 = "x[0] + {dt:.6f}{L}*u[0]"; xx2 = "x[1] + {dt:.6f}{L}*u[1]"; xx3 = "x[2]"; }}
growth{{ useode = "false"; maxposts = "64"; rr1 = "r[0] + {dt * w:.6f}{L}"; rr2 = "r[1] + {dt * w:.6f}{L}"; rr3 = "0.0"; }}
safe{{ count="1"; s1{{type="rectangle"; h="{{0.0,{ub:.4f}}},{{0.0,{ub:.4f}}},{{-0.50,1.50}}";}} }}
obstacles{{ count="0"; }}
"""

    def header(self):
        c, L = self.k * self.eta, "f"
        return "\n".join([
            "// generated by nova2scots.rcm: the lateral disc of the port, for both arms",
            "void post_ODE(concrete_t* xx, concrete_t* rr, const concrete_t* x, const concrete_t* r, const concrete_t* u) {",
            f"  concrete_t l1 = x[0] - {c:.6f}{L}, l2 = x[1] - {c:.6f}{L};",
            f"  if (l1*l1 + l2*l2 > {self.r2_max:.6f}{L}) {{ xx[0] = 1.0e9{L}; }}   // shaft more than {self.radius:g} mm from the port",
            "}", ""])

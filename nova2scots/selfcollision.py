"""
Self-collision clearance of one arm: the smallest distance (mm) between its own parts that are not neighbours in the
chain (base, Link1 .. Link6 from the robot's URDF meshes, and the instrument's housing and shaft), in the MuJoCo model
of nova2scots/mjscene.py.

User 2026-12-31 (tube_cut online on the REAL arms: the gripper arm folded, J3 ~122, J4 ~-190, and its wrist Link5
hit its own upper arm Link2 at 12:51:28): the specification had no self-collision; jointspec.py now makes every cell
whose clearance can drop under joint_limits.self_clearance_mm a keep-out, and the goto / home checks keep it too.

Two stages per pair of parts (a lower bound of the real distance either way):
    1. MuJoCo's mj_geomDistance on the convex hulls (fast; a hull is never smaller than its mesh, so this is never
       more than the real distance, but much less for a concave link: Link3-Link5 -9 mm where the meshes are 31 mm
       apart). At or above CAP_MM nothing more is needed: the pair counts as CAP_MM.
    2. Under CAP_MM: the real surfaces, sampled densely (area-weighted points + every vertex, in the link's own frame,
       a k-d tree per part): the nearest sample pair, minus the two parts' sampling gaps (the largest distance from
       any surface point to its nearest sample, measured once per part). Checked on the recorded real run: 0.1 mm
       between Link2 and Link5 at the hit, 15 mm 1.5 s earlier.
Values are min(distance, CAP_MM): a capped clearance changes no faster than the real one, so jointspec's per-cell
bound from the neighbouring nodes stays valid.
"""

import struct

import mujoco
import numpy as np

CAP_MM = 20.0               # clearances at or above this count as this (the limit used is 10 mm)
SAMPLES = 120000            # surface samples per link mesh
_SEGMENTS = ["base"] + [f"Link{i}" for i in range(1, 7)] + ["instrument"]
INSTRUMENT_BODIES = ("inst1", "roll")   # housing box, shaft cylinder (the small wrist and jaws at the tip: not here)


def _stl(path):
    b = open(path, "rb").read()
    n = struct.unpack_from("<I", b, 80)[0]
    a = np.frombuffer(b, dtype=np.dtype([("n", "<3f4"), ("v", "<3f4", (3,)), ("x", "<u2")]), count=n, offset=84)
    return a["v"].astype(float) * 1000.0                    # (n, 3, 3) mm, the link's own frame


def _sample_triangles(tri, k, rng):
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    i = rng.choice(len(tri), k, p=area / area.sum())
    r1, r2 = rng.random(k), rng.random(k)
    s = np.sqrt(r1)
    return (1 - s)[:, None] * tri[i, 0] + (s * (1 - r2))[:, None] * tri[i, 1] + (s * r2)[:, None] * tri[i, 2]


def _box_triangles(h):
    """The 12 triangles of a box with half sizes h (mm), centred."""
    c = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float) * h
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return np.array([[c[a], c[b], c[d]] for a, b, cc, d in faces for (a, b, d) in ((a, b, cc), (a, cc, d))])


def _cylinder_triangles(r, hl, n=96):
    t = np.linspace(0, 2 * np.pi, n + 1)
    ring = lambda z: np.stack([r * np.cos(t), r * np.sin(t), np.full_like(t, z)], 1)   # noqa: E731
    lo, hi = ring(-hl), ring(hl)
    tri = []
    for i in range(n):
        tri += [[lo[i], lo[i + 1], hi[i + 1]], [lo[i], hi[i + 1], hi[i]],
                [[0, 0, -hl], lo[i + 1], lo[i]], [[0, 0, hl], hi[i], hi[i + 1]]]
    return np.array(tri, float)


class _Part:
    """Surface samples of one part in its own frame (a body's, or a primitive geom's), with a k-d tree and the
    sampling gap (mm): every surface point is within `gap` of a sample."""

    COARSE = 8                       # every 8th sample is a coarse one (the first pass)

    def __init__(self, tri, rng, k):
        from scipy.spatial import cKDTree
        self.points = np.vstack([_sample_triangles(tri, k, rng), tri.reshape(-1, 3)])
        self.tree = cKDTree(self.points)
        test = _sample_triangles(tri, 60000, rng)
        self.gap = float(self.tree.query(test)[0].max())
        self.lo, self.hi = self.points.min(0), self.points.max(0)
        self.coarse = self.points[::self.COARSE]
        d, self.owner = cKDTree(self.coarse).query(self.points)     # each sample's nearest coarse sample
        self.spread = float(d.max())                                # how far a sample is from its coarse one


class SelfClearance:
    """clearance(arm, q_deg) -> (mm, 'partA-partB'), capped at CAP_MM, for non-adjacent parts of that arm."""

    def __init__(self, cfg, scene=None):
        import copy
        from .mjscene import Scene, description_dir
        if scene is None:
            # joint_limits.self_housing_z: the instrument box along the shaft used HERE (instrument.housing.z, the
            # other checks' box, is stretched 100 mm toward the flange to match a measured box spacing)
            hz = (cfg.get("joint_limits") or {}).get("self_housing_z")
            if cfg.instrument.housing.get("parts"):
                hz = None                       # (the measured box, instrument.housing.parts, 2026-12-31)
            c = cfg
            if hz is not None:
                c = copy.deepcopy(cfg)
                c.instrument.housing.z = [float(v) for v in hz]
            scene = Scene(c)
        self.scene = scene
        m = self.scene.model
        rng = np.random.default_rng(0)
        meshes = description_dir(cfg) / "meshes"
        link_parts = {}
        for n in _SEGMENTS[:-1]:
            path = meshes / f"{'base_link' if n == 'base' else n}.STL"
            link_parts[n] = _Part(_stl(path), rng, SAMPLES) if path.exists() else None
        self.pairs = {}
        for arm in ("right", "left"):
            seg = {}
            for g in range(m.ngeom):
                body = int(m.geom_bodyid[g])
                name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, body) or ""
                if not name.startswith(arm + "_"):
                    continue
                part = name[len(arm) + 1:]
                if part in _SEGMENTS[:-1]:
                    p = link_parts[part]
                    seg[g] = (_SEGMENTS.index(part), part, p, ("body", body))
                elif part in INSTRUMENT_BODIES:
                    size = 1000.0 * m.geom_size[g]
                    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
                        tri = _box_triangles(size[:3])
                    elif m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
                        tri = _cylinder_triangles(size[0], size[1])
                    else:
                        tri = None
                    p = _Part(tri, rng, 30000) if tri is not None else None
                    seg[g] = (7, "instrument", p, ("geom", g))
            self.pairs[arm] = [(g1, g2, f"{a[1]}-{b[1]}", a, b)
                               for g1, a in seg.items() for g2, b in seg.items() if g1 < g2 and abs(a[0] - b[0]) >= 2]

    def _frame(self, ref):
        d = self.scene.data
        kind, i = ref
        if kind == "body":
            return d.xmat[i].reshape(3, 3), d.xpos[i] * 1000.0
        return d.geom_xmat[i].reshape(3, 3), d.geom_xpos[i] * 1000.0

    def _accurate(self, a, b):
        """Lower bound (mm) of the distance between parts a and b from their surface samples, or None."""
        pa, pb = a[2], b[2]
        if pa is None or pb is None:
            return None
        Ra, ta = self._frame(a[3])
        Rb, tb = self._frame(b[3])
        M, off = Rb.T @ Ra, (tb - ta) @ Ra                    # b's frame -> a's frame (row vectors)
        reach = CAP_MM + pa.gap + pb.gap + pb.spread
        Xc = pb.coarse @ M + off                              # pass 1: b's coarse samples
        dc = np.full(len(Xc), np.inf)
        near = np.all((Xc >= pa.lo - reach) & (Xc <= pa.hi + reach), axis=1)
        if near.any():
            dc[near] = pa.tree.query(Xc[near], distance_upper_bound=reach)[0]
        d_c = float(dc.min())
        if not d_c - pb.spread - pa.gap - pb.gap < CAP_MM:   # even the closest fine sample is >= d_c - spread
            return CAP_MM
        # pass 2: the fine samples whose coarse one is within d_c + spread (the closest fine sample is among them)
        pick = (dc <= d_c + pb.spread)[pb.owner]
        X = pb.points[pick] @ M + off
        dmin = float(pa.tree.query(X, distance_upper_bound=reach)[0].min())
        return min(CAP_MM, dmin - pa.gap - pb.gap) if np.isfinite(dmin) else CAP_MM

    def clearance(self, arm, q_deg, theta=(0.0, 0.0, 0.0)):
        sc = self.scene
        sc.set_arm(arm, q_deg, theta)
        mujoco.mj_kinematics(sc.model, sc.data)
        best, which = CAP_MM, ""
        for g1, g2, name, a, b in self.pairs[arm]:
            d = 1000.0 * mujoco.mj_geomDistance(sc.model, sc.data, g1, g2, CAP_MM / 1000.0, None)
            if d < CAP_MM:
                acc = self._accurate(a, b)
                d = max(d, acc) if acc is not None else d     # both are lower bounds: the larger is the tighter
            if d < best:
                best, which = d, name
        return best, which


_CACHE = {}


def shared(cfg):
    """One SelfClearance per process and configuration (the scene and the samples take a few seconds)."""
    from .controller import config_hash
    key = config_hash(cfg)
    if key not in _CACHE:
        _CACHE.clear()
        _CACHE[key] = SelfClearance(cfg)
    return _CACHE[key]


def shoulder_distance(q_deg):
    """mm from the J5-J6 axes' intersection (the wrist point) to the plane of the J1 and J2 axes: 0 = the shoulder
    singularity of the Nova user guide V1.5 sec. 4 ("Singularity Point"; elbow: J3 = 0, wrist: J5 = 0 / 180 are
    Arm.singularity_ok's j3_min / j5_min)."""
    from .vendor import kinematics as kin
    F = kin.joint_frames(q_deg)
    z1, o1, z2 = F[0][:3, 2], F[0][:3, 3], F[1][:3, 2]
    z5, o5, z6, o6 = F[4][:3, 2], F[4][:3, 3], F[5][:3, 2], F[5][:3, 3]
    w0 = o5 - o6
    a, b, c, d, e = z5 @ z5, z5 @ z6, z6 @ z6, z5 @ w0, z6 @ w0
    den = a * c - b * b
    s5, s6 = (b * e - c * d) / den, (a * e - b * d) / den
    wrist = 0.5 * ((o5 + s5 * z5) + (o6 + s6 * z6))
    n = np.cross(z1, z2)
    n = n / np.linalg.norm(n)
    return float(abs(n @ (wrist - o1)))

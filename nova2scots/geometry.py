"""
Task geometry: workspace box, keep-out boxes (raw and inflated), speed zones, robot base frames.

Every keep-out is an axis-aligned box in the world frame (origin at the sponge table's front corner on the
knife side, see config/params.yaml, mm). Inflation depends on the arm (its tip-error allowance), so
build_world takes the arm. Base poses: robots.right_base_xy / base_z / right_base_yaw_deg and
robots.left_base_xy (default: right + base_distance along x) / left_base_z / left_base_yaw_deg (scripts/teach_points.py
measures them). Each arm PLANS in a frame parallel to the world with its origin at the base (a pure translation:
keep-outs stay axis-aligned for SCOTS); the base yaw is applied only inside arm.Arm, where the robot kinematics run.

Adapted from rob8501_safe_teleop/safe_teleop/geometry.py (this group, 2026-11): Box / Zone / World
unchanged; build_world per arm; base_pose added; the matplotlib plots dropped (the viewer draws instead).
"""

from dataclasses import dataclass

import numpy as np

from .config import derived


@dataclass
class Box:
    lo: np.ndarray
    hi: np.ndarray
    name: str = ""

    def __post_init__(self):
        self.lo = np.asarray(self.lo, float)
        self.hi = np.asarray(self.hi, float)

    def inflate(self, d, name=None):
        d = np.broadcast_to(np.asarray(d, float), (3,))
        return Box(self.lo - d, self.hi + d, name or self.name)

    def shift(self, offset):
        return Box(self.lo + offset, self.hi + offset, self.name)

    def contains(self, p):
        p = np.asarray(p, float)
        return np.all((p >= self.lo) & (p <= self.hi), axis=-1)

    def distance(self, p):
        """Signed distance (mm): > 0 outside the box, < 0 inside (depth of penetration)."""
        p = np.asarray(p, float)
        outside = np.maximum(np.maximum(self.lo - p, p - self.hi), 0.0)
        out = np.linalg.norm(outside, axis=-1)
        inside = np.min(np.minimum(p - self.lo, self.hi - p), axis=-1)
        return np.where(out > 0.0, out, -np.maximum(inside, 0.0))

    def as_pfaces(self):
        return ",".join(f"{{{lo:.4f},{hi:.4f}}}" for lo, hi in zip(self.lo, self.hi))

    def volume(self):
        return float(np.prod(np.maximum(self.hi - self.lo, 0.0)))


@dataclass
class Zone:
    box: Box          # cells whose centre lies in this box get the cap (true zone + cell/motion margins)
    cap: float        # mm/s, max |u|_inf allowed
    true_box: Box = None   # the zone itself (what the guarantee refers to)


@dataclass
class World:
    workspace: Box
    keepouts: list    # raw boxes (true geometry, used for margins in the evaluation)
    avoid: list       # inflated boxes (given to SCOTS)
    zones: list       # strictest first
    free_cap: float
    sponge_top: Box   # sponge volume (for plots / evaluation)
    depth_limit_z: float
    info: dict

    def cap_at(self, p, true_zones=False):
        """Speed cap (mm/s) for points p (..., 3): the strictest zone containing p. true_zones=False
        uses the cell-centre boxes the controller was built with; True uses the zones themselves."""
        p = np.asarray(p, float)
        cap = np.full(p.shape[:-1], self.free_cap)
        for zone in reversed(self.zones):
            cap = np.where((zone.true_box if true_zones else zone.box).contains(p), zone.cap, cap)
        return cap

    def shift(self, offset):
        offset = np.asarray(offset, float)
        return World(self.workspace.shift(offset), [b.shift(offset) for b in self.keepouts],
                     [b.shift(offset) for b in self.avoid], [Zone(z.box.shift(offset), z.cap, z.true_box.shift(offset)) for z in self.zones],
                     self.free_cap, self.sponge_top.shift(offset), self.depth_limit_z + offset[2], self.info)


def build_world(cfg, arm="right"):
    """World-frame geometry from the config, keep-outs inflated for `arm`'s allowance."""
    t, d = cfg.task, derived(cfg, arm)
    eta, dt, zones = cfg.grid.eta_x, cfg.timing.delta, cfg.speed_zones
    sp = t.sponge
    cx, cy = sp.center_xy
    hx, hy = sp.size_xy[0] / 2.0, sp.size_xy[1] / 2.0
    ws = Box([t.workspace.x[0], t.workspace.y[0], t.workspace.z[0]],
             [t.workspace.x[1], t.workspace.y[1], t.workspace.z[1]], "workspace")
    zlo = ws.lo[2] - 50.0                                  # boxes reach below the workspace floor
    keep = frame_boxes(cfg) + load_cell_boxes(cfg)
    px, py = t.camera_pole.center_xy
    r = t.camera_pole.radius
    keep.append(Box([px - r, py - r, t.camera_pole.z[0]], [px + r, py + r, t.camera_pole.z[1]], "camera pole"))
    keep.append(camera_box(cfg))
    keep += [o["box"] for o in obstacles(cfg)]             # T9: task obstacles (a pencil standing in the sponge)
    keep += platform_boxes(cfg)                            # 2026-11-25: the load-cell plate behind the sponge
    stand = wax_stand(cfg)                                 # task_setups/wax_layers: the wax's solid stand
    depth_z = sp.top_z - sp.d_max
    if t.frame.get("present", True):
        inner = frame_inner(cfg)
        depth = Box([inner.lo[0], inner.lo[1], zlo], [inner.hi[0], inner.hi[1], depth_z], "depth limit")
    else:                                                  # sponge on the table: the limit is a floor over the whole
        depth = Box([ws.lo[0] - 100.0, ws.lo[1] - 100.0, zlo], [ws.hi[0] + 100.0, ws.hi[1] + 100.0, depth_z],
                    "depth limit")                         # workspace (it also keeps the tips off the table)
    touch = (cfg.errors.get("depth_touch") or {}).get(arm) is not None
    lc_names = {b.name for b in load_cell_boxes(cfg)}
    # 2026-12-20: the plate (and any platform box) wholly below the depth limit, as the load cells: the depth limit
    # (certified with the same touch-measured height error) already keeps the tip above it; with the 10 mm obstacle
    # distance on top of the full inflation (28.5 mm upward) the plate's keep-out came over the rope_cut's cut (z 76,
    # 24 mm above the plate)
    lc_names |= {b.name for b in platform_boxes(cfg) if b.hi[2] <= depth_z}

    def grow(b):
        # load cells, for an arm whose tip height at the sponge was measured by touch: sideways the full inflation,
        # vertically the touch-measured depth inflation (the same height error the depth limit uses; the bars lie
        # under the sponge's edges, below the depth limit) + the obstacle distance
        if touch and b.name in lc_names:
            return b.inflate([d.inflation, d.inflation, d.inflation_up], b.name)
        return b.inflate(d.inflation, b.name)
    avoid = [grow(b) for b in keep] + [depth.inflate(d.inflation_depth, "depth limit")]
    if stand is not None:                                  # sideways the full inflation, upward the height error only
        keep.append(stand)
        avoid.append(stand.inflate([d.inflation, d.inflation, d.inflation_up], stand.name))
    keep.append(depth)
    # zones: a cell centre inside the box gets the cap; laterally grown by half a cell plus one step at
    # the outer speed (the tip may sit anywhere in the cell and moves between samples)
    m_slow = eta / 2.0 + zones.free * dt
    m_sponge = eta / 2.0 + zones.slow * dt
    lat = t.slow_zone_lateral_margin
    slow = Box([cx - hx - lat - m_slow, cy - hy - lat - m_slow, zlo],
               [cx + hx + lat + m_slow, cy + hy + lat + m_slow, sp.top_z + d.slow_zone_height + eta / 2.0], "slow zone")
    sponge = Box([cx - hx - m_sponge, cy - hy - m_sponge, zlo],
                 [cx + hx + m_sponge, cy + hy + m_sponge, sp.top_z + d.sponge_zone_margin + eta / 2.0], "sponge zone")
    slow_true = Box([cx - hx - lat, cy - hy - lat, zlo], [cx + hx + lat, cy + hy + lat, sp.top_z + d.slow_zone_height],
                    "slow zone")
    sponge_true = Box([cx - hx, cy - hy, zlo], [cx + hx, cy + hy, sp.top_z + d.sponge_zone_margin], "sponge zone")
    sponge_volume = Box([cx - hx, cy - hy, sp.top_z - sp.thickness], [cx + hx, cy + hy, sp.top_z], "sponge")
    return World(ws, keep, avoid, [Zone(sponge, zones.sponge, sponge_true), Zone(slow, zones.slow, slow_true)],
                 zones.free, sponge_volume, depth_z, dict(d))


def obstacles(cfg):
    """Task obstacles (task.obstacles, set from tasks.<task>.obstacles by config.for_task; T9, 2026-11-24): upright
    rods (centre_xy, radius, z [bottom, top]), as in the Franka project's environment obstacles (fixed boxes in the
    pFaces obstacle set, every instrument part checked against them). Each gives {name, seg (bottom, top), radius,
    box}: the box is a tip keep-out (inflated like the others for the certificate), seg / radius the shaft check."""
    out = []
    for i, o in enumerate(cfg.task.get("obstacles") or []):
        x, y = (float(v) for v in o["center_xy"])
        r = float(o["radius"])
        z0, z1 = (float(v) for v in o["z"])
        name = str(o.get("name") or f"obstacle {i + 1}")
        out.append({"name": name, "seg": (np.array([x, y, z0]), np.array([x, y, z1])), "radius": r,
                    "box": Box([x - r, y - r, z0], [x + r, y + r, z1], name)})
    return out


def platform_boxes(cfg):
    """The load-cell plate and the slider block on it (task.platform.boxes, 2026-11-25 setup), [] when absent. Each box
    is a tip keep-out (build_world) and a shaft obstacle (monitors.shafts, clearance.clearances)."""
    p = cfg.task.get("platform")
    if not p or not p.get("present", False):
        return []
    return [Box(b["lo"], b["hi"], str(b.get("name") or f"platform {i + 1}")) for i, b in enumerate(p["boxes"])] \
        + rope_box_walls(cfg)


def rope_box_walls(cfg):
    """Task setup rope (task_setups/rope): the clear box's bottom and four walls, [] without task.rope_box. Each is a
    tip keep-out and a shaft obstacle, like the plate (platform_boxes adds them). The box is open at the top."""
    rb = cfg.task.get("rope_box")
    if not rb or rb.get("solid", False):       # solid: a silicone block (rope_block), cut like the sponge: no walls
        return []
    (cx, cy), (L, W), (z0, z1), t = rb["center_xy"], rb["size_xy"], rb["z"], float(rb["wall"])
    x0, x1, y0, y1 = cx - L / 2, cx + L / 2, cy - W / 2, cy + W / 2
    return [Box([x0, y0, z0], [x1, y1, z0 + t], "box bottom"),
            Box([x0, y0, z0], [x1, y0 + t, z1], "box wall front"),
            Box([x0, y1 - t, z0], [x1, y1, z1], "box wall back"),
            Box([x0, y0, z0], [x0 + t, y1, z1], "box wall knife side"),
            Box([x1 - t, y0, z0], [x1, y1, z1], "box wall gripper side")]


def rope_block(cfg):
    """Task setup rope_cut (task.rope_box.solid): the clear silicone block the rope is embedded in, or None. It is
    cut material like the sponge (it stands where the sponge stands, with the sponge's footprint and height): NOT a
    keep-out. The tips are kept off the rope by the depth limit (task.sponge.d_max, set to the rope's top)."""
    rb = cfg.task.get("rope_box")
    if not rb or not rb.get("solid", False):
        return None
    (cx, cy), (L, W), (z0, z1) = rb["center_xy"], rb["size_xy"], rb["z"]
    return Box([cx - L / 2, cy - W / 2, z0], [cx + L / 2, cy + W / 2, z1], "silicone block")


def wax_layers(cfg):
    """Task setup wax_layers (task.wax): the layers that are REMOVED, TOP FIRST, as (z bottom, z top) in world mm; []
    without task.wax. task.wax.layers of task.wax.layer mm each from the top (default: the whole height in that many
    layers). The wax is cut material: not a keep-out (its stand is one: wax_stand)."""
    w = cfg.task.get("wax")
    if not w:
        return []
    z0, z1, n = float(w.z[0]), float(w.z[1]), int(w.layers)
    t = float(w.get("layer", (z1 - z0) / n))
    if n * t > z1 - z0 + 1e-9:
        raise ValueError(f"task.wax: {n} layers of {t} mm do not fit in the {z1 - z0} mm wax")
    return [(z1 - (i + 1) * t, z1 - i * t) for i in range(n)]


def wax_strip_axis(cfg):
    """The world axis (0 x, 1 y) the wax is split along into strips: the axis of task.wax.first_strip (default "-y")."""
    first = str(((cfg.task.get("wax") or {}).get("first_strip")) or "-y")
    if first not in ("-x", "+x", "-y", "+y"):
        raise ValueError(f"task.wax.first_strip: '-x', '+x', '-y' or '+y', not {first!r}")
    return 0 if first[1] == "x" else 1


def wax_strips(cfg):
    """Task setup wax_layers: the knife's passes per layer (task.wax.passes, default 1; user 2026-12-19: "wider
    cylinder, several passes"): the wax split into that many equal strips along the axis of task.wax.first_strip
    (wax_strip_axis), [(lo, hi)] in world mm along it, in the order the knife cuts them: from the side task.wax.first_strip
    names ("-y": low y first, the default; user 2026-12-19: the blade's heel at the rim on the first pass, then further
    in). One pass of the blade cuts one strip of a layer (its blade, centred on the strip and along the same axis, is
    longer than the strip is wide)."""
    w = cfg.task.get("wax")
    if not w:
        return []
    ax = wax_strip_axis(cfg)
    c, R, n = float(w.center_xy[ax]), float(w.radius), int(w.get("passes", 1))
    out = [(c - R + k * 2 * R / n, c - R + (k + 1) * 2 * R / n) for k in range(n)]
    return out[::-1] if str(w.get("first_strip", "-y"))[0] == "+" else out


def wax_strip_outline(cfg, lo, hi, n=24, axis=1):
    """The wax's outline between lo and hi along `axis` (the circle cut by the two lines): [(x, y)] counterclockwise."""
    w = cfg.task.wax
    (cx, cy), R = (float(v) for v in w.center_xy), float(w.radius)
    if axis == 0:                                     # x strips: the y-strip outline of the wax mirrored about x = y
        pts = wax_strip_outline(_wax_swapped(cfg), lo, hi, n, 1)
        return [(y, x) for x, y in pts[::-1]]
    a = np.arcsin(np.clip((np.array([lo, hi]) - cy) / R, -1.0, 1.0))
    right = [(cx + R * np.cos(t), cy + R * np.sin(t)) for t in np.linspace(a[0], a[1], n)]
    left = [(cx - R * np.cos(t), cy + R * np.sin(t)) for t in np.linspace(a[1], a[0], n)]
    return right + left


def _wax_swapped(cfg):
    from types import SimpleNamespace
    w = cfg.task.wax
    return SimpleNamespace(task=SimpleNamespace(wax=SimpleNamespace(center_xy=[float(w.center_xy[1]), float(w.center_xy[0])],
                                                                    radius=float(w.radius))))


def wax_base(cfg):
    """The wax left on its stand under the removed layers, (z bottom, z top), or None (all of it is removed)."""
    w = cfg.task.get("wax")
    lay = wax_layers(cfg)
    if not lay or lay[-1][0] <= float(w.z[0]) + 1e-9:
        return None
    return float(w.z[0]), lay[-1][0]


def wax_stand(cfg):
    """The solid stand under the wax (task.wax.stand: half_xy, z [bottom, top]) as a Box, or None. A tip keep-out
    (build_world): grown sideways by the full tip-error inflation and upward by the height error only, as the
    load-cell bars (user 2026-12-18)."""
    w = cfg.task.get("wax")
    st = (w or {}).get("stand")
    if not st:
        return None
    (cx, cy), h = (float(v) for v in w.center_xy), float(st.half_xy)
    return Box([cx - h, cy - h, float(st.z[0])], [cx + h, cy + h, float(st.z[1])], "wax stand")


def rope_points(cfg):
    """The rope's centre line (world mm): up from the knife-side end, along x at mid-height, up to the gripper-side
    end. [] without task.rope_box."""
    rb = cfg.task.get("rope_box")
    if not rb or not rb.get("rope"):                       # (task_setups/tube_cut: the block without a rope)
        return []
    r = rb["rope"]
    (cx, cy), (L, _), (z0, z1) = rb["center_xy"], rb["size_xy"], rb["z"]
    xa, xb = cx - L / 2 + float(r["inset"]), cx + L / 2 - float(r["inset"])
    mid, top, b = (z0 + z1) / 2, z1 + float(r["end_above"]), float(r["bend"])
    return [np.array(v, float) for v in ((xa, cy, top), (xa, cy, mid + b), (xa + b, cy, mid), (xb - b, cy, mid),
                                         (xb, cy, mid + b), (xb, cy, top))]


def tube_points(cfg):
    """Task setup tube_cut (task.tube): the tube's centre line lying on the block's top, from its START (the end the
    gripper holds first, task.tube.ends[0]) to its far end (world mm); [] without task.tube. Cut material, not a
    keep-out (as the rope)."""
    tb = cfg.task.get("tube")
    if not tb:
        return []
    z = float(tb["z"])
    return [np.array([float(e[0]), float(e[1]), z]) for e in tb["ends"]]


def frame_inner(cfg):
    """The open window of the frame plate (x, y; z = the plate)."""
    f = cfg.task.frame
    lo = np.array([f.origin_xy[0] + f.rim, f.origin_xy[1] + f.rim, f.plate_z[0]])
    hi = np.array([f.origin_xy[0] + f.outer_xy[0] - f.rim, f.origin_xy[1] + f.outer_xy[1] - f.rim, f.plate_z[1]])
    return Box(lo, hi, "frame window")


def frame_boxes(cfg):
    """The frame: a flat plate with an open window = 4 bars, z = plate_z (nothing rises above it)."""
    f = cfg.task.frame
    if not f.get("present", True):                        # 2026-11-19: frame removed, sponge on the table
        return []
    x0, y0 = f.origin_xy
    x1, y1 = x0 + f.outer_xy[0], y0 + f.outer_xy[1]
    w, (z0, z1) = f.rim, f.plate_z
    return [Box([x0, y0, z0], [x1, y0 + w, z1], "frame front"),
            Box([x0, y1 - w, z0], [x1, y1, z1], "frame back"),
            Box([x0, y0 + w, z0], [x0 + w, y1 - w, z1], "frame right"),
            Box([x1 - w, y0 + w, z0], [x1, y1 - w, z1], "frame left")]


def load_cell_boxes(cfg, exposed=True):
    """One box per side: the load-cell pair (bars on their housings) from the sponge edge out to the plate's outer
    edge (the housings stand on the rim), pair_width wide, centred on the side, z 30..60. exposed=False also
    includes the part under the sponge (viewer)."""
    t, lc = cfg.task, cfg.task.load_cells
    if not lc.get("present", True) or not cfg.task.frame.get("present", True):   # 2026-11-19: removed
        return []
    cx, cy = t.sponge.center_xy
    hx, hy = t.sponge.size_xy[0] / 2.0, t.sponge.size_xy[1] / 2.0
    f = cfg.task.frame
    inner = Box([*f.origin_xy, 0], [f.origin_xy[0] + f.outer_xy[0], f.origin_xy[1] + f.outer_xy[1], 0])
    under = 0.0 if exposed else lc.under_sponge
    z0, z1 = lc.bar_top_z - lc.housing_height, lc.bar_top_z
    w = lc.pair_width / 2.0
    return [Box([cx + hx - under, cy - w, z0], [inner.hi[0], cy + w, z1], "load cells +x"),
            Box([inner.lo[0], cy - w, z0], [cx - hx + under, cy + w, z1], "load cells -x"),
            Box([cx - w, cy + hy - under, z0], [cx + w, inner.hi[1], z1], "load cells +y"),
            Box([cx - w, inner.lo[1], z0], [cx + w, cy - hy + under, z1], "load cells -y")]


def camera_pose(cfg):
    """(centre, R) of the depth camera body, world mm: hung `offset` from the pole toward the sponge, underside
    at underside_z, optical axis (camera -z, as in MuJoCo) aimed at look_at, long side horizontal."""
    cam, pole = cfg.task.camera, cfg.task.camera_pole
    target = np.asarray(cam.look_at, float)
    pole_xy = np.asarray(pole.center_xy, float)
    d = target[:2] - pole_xy
    xy = pole_xy + cam.offset * d / np.linalg.norm(d)
    centre = np.array([xy[0], xy[1], cam.underside_z + cam.size[2] / 2.0])
    f = target - centre
    f /= np.linalg.norm(f)
    x = np.cross(f, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    z = -f
    y = np.cross(z, x)
    return centre, np.column_stack([x, y, z])


def camera_box(cfg):
    """Axis-aligned bounding box of the (tilted) camera body: a keep-out for tips and shafts."""
    centre, R = camera_pose(cfg)
    half = np.abs(R) @ (np.asarray(cfg.task.camera.size, float) / 2.0)
    return Box(centre - half, centre + half, "camera")


def rot_z(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]])


def base_pose(cfg, arm):
    """4x4 pose of an arm's base in the world frame (mm)."""
    r = cfg.robots
    T = np.eye(4)
    x, y = r.right_base_xy
    if arm == "right":
        T[:3, 3] = [x, y, r.base_z]
        T[:3, :3] = rot_z(r.get("right_base_yaw_deg") or 0.0)
    else:
        xy = r.get("left_base_xy") or [x + r.base_distance, y]
        z = r.get("left_base_z")
        T[:3, 3] = [xy[0], xy[1], r.base_z if z is None else z]
        T[:3, :3] = rot_z(r.left_base_yaw_deg)
    return T


def base_yaw_rotation(cfg, arm):
    """Rotation from the arm's true base frame to its planning frame (world-aligned, origin at the base)."""
    return base_pose(cfg, arm)[:3, :3]


def arm_offset(cfg, arm):
    """World -> planning-frame translation (mm): planning frames are world-aligned, at the base origin."""
    return -base_pose(cfg, arm)[:3, 3]


def world_in_arm(cfg, arm, world=None):
    return (world or build_world(cfg, arm)).shift(arm_offset(cfg, arm))


def build_arm_world(cfg, arm):
    """The geometry one arm's controllers are synthesized for, in THAT arm's base frame: the task keep-outs plus
    this arm's reach / singularity limits (grown by one cell and one free-speed step; tip and camera errors do
    not apply to them). From rob8501 safe_teleop/geometry.py."""
    from .arm import reach_keepouts
    world = build_world(cfg, arm)
    if (cfg.get("rcm") or {}).get("enabled"):            # the tool pivots: the reach of the pivoting tool (rcm.py)
        from .arm import Arm
        off = arm_offset(cfg, arm)
        reach, frac = Arm(cfg, arm).pivot.reach_boxes(cfg, world.workspace.shift(off))
        reach = [b.shift(-off) for b in reach]                                      # back to the world frame
    else:
        reach, frac = reach_keepouts(cfg, arm)
    grow = cfg.grid.eta_x + cfg.speed_zones.free * cfg.timing.delta
    world.keepouts = world.keepouts + reach
    world.avoid = world.avoid + [b.inflate(grow, b.name) for b in reach]
    world.info = dict(world.info, reach_safe_fraction=frac, reach_boxes=len(reach))
    return world.shift(arm_offset(cfg, arm))

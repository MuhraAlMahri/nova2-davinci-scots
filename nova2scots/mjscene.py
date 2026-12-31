"""
MuJoCo scene for kinematic playback: both Nova 2 arms, both instruments, the sponge setup and the overlays.

    scene = Scene(cfg)                                    # builds the MJCF from the config (no files written)
    scene.set_arm("right", q_deg, theta_rad=(0, 0, 0))    # joints (deg, as the Nova 2) and wrist angles (rad)
    scene.forward()
    scene.tip("right")                                    # tip position, world frame, mm
    scene.shaft("right")                                  # (tip, housing end of the exposed shaft), world, mm

Kinematic only (no dynamics): qpos is set and mj_kinematics places the bodies.

Arms. Bodies, joints and meshes come from Dobot's nova2_robot.urdf (third_party/nova2_description, fetched
by scripts/setup_assets.sh). Without it the links are drawn as capsules between the joint origins (the
kinematics are the same either way: the joint origins are also in nova2scots/vendor/kinematics.py).

Instruments. Each instrument is the PDF chain (docs/instrument_kinematics.pdf, eq. 1): frame {1} fixed to
the flange (Link6) by 0T1 (eq. 8), then three hinges: roll theta1 about z1 at {1}; pitch theta2 about x2 at
{2} = {1} + c z1; yaw theta3 about y3 at {3} = {2} + d z3; tip site at {4} = {3} + e z4. So the MuJoCo tip
equals flange_pose(q) @ flange_to_tip(arm, theta) (tests/test_scene.py).

Overlays live in geom groups that the renderer (and the interactive viewer, keys 0-5) can switch:
    0 robots + instruments   1 setup (table, stands, sponge, frame, load cells, pole, camera)
    3 inflated keep-outs (what SCOTS avoids)   4 workspace box   5 speed zones
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

from . import geometry, instrument as ins
from .config import ROOT, tip_error

ARMS = ins.ARMS
MM = 1e-3
GROUP = {"robot": 0, "setup": 1, "keepout": 3, "workspace": 4, "zones": 5}
COLORS = {
    "robot": "0.82 0.84 0.90 1", "robot_dark": "0.25 0.27 0.30 1",
    "pivot": "1.0 0.55 0.0 1", "pivot_disc": "1.0 0.55 0.0 0.35",     # task_setups/rcm: the pivot point, its 5 mm disc
    "tube": "0.85 0.30 0.28 1",                                       # task_setups/tube_cut: the tube
    "clear_box": "0.75 0.88 0.95 0.28", "rope": "0.05 0.05 0.05 1",   # task_setups/rope: the silicone box, the rope
    "housing": "0.15 0.35 0.65 1", "shaft": "0.55 0.57 0.60 1", "wrist": "0.30 0.30 0.32 1",
    "knife": "0.85 0.86 0.90 1", "gripper": "0.20 0.20 0.22 1",
    "suction": "0.15 0.45 0.75 1", "suction_mouth": "0.05 0.15 0.30 1",    # task_setups/wax_layers: the suction nozzle
    "wax": "0.96 0.88 0.62 1", "wax_cut": "0.90 0.70 0.35 1",               # task_setups/wax_layers: wax, a cut layer
    "orange": "1.0 0.50 0.05 1", "yellow": "1.0 0.86 0.15 1",
    "black": "0.07 0.07 0.08 1", "white": "0.93 0.93 0.91 1",
    "frame": "0.06 0.06 0.07 1", "lc_housing": "0.22 0.23 0.25 1", "lc_bar": "0.75 0.77 0.80 1",
    "pole": "0.35 0.36 0.38 1", "obstacle": "0.95 0.75 0.1 1", "camera": "0.12 0.12 0.14 1",
    "table_top": "0.45 0.70 0.88 1", "leg": "0.80 0.80 0.82 1",
    "keepout": "0.90 0.15 0.10 0.07", "workspace": "0.55 0.25 0.75 0.06",
    "slow": "0.15 0.65 0.25 0.07", "sponge_zone": "0.15 0.45 0.85 0.10",
}


def _quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


def _fmt(v):
    return " ".join(f"{x:.9g}" for x in np.ravel(v))


def _rpy_matrix(r, p, y):
    """URDF rpy (fixed axes x, y, z): R = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def read_urdf(path):
    """[(link, joint origin xyz (m), R (3x3), axis)] for joint1..joint6, plus the base link name."""
    root = ET.parse(path).getroot()
    chain = []
    for j in root.findall("joint"):
        if j.get("type") != "revolute":
            continue
        o = j.find("origin")
        xyz = np.array([float(v) for v in o.get("xyz").split()])
        rpy = [float(v) for v in o.get("rpy").split()]
        axis = np.array([float(v) for v in j.find("axis").get("xyz").split()])
        chain.append((j.find("child").get("link"), xyz, _rpy_matrix(*rpy), axis))
    return chain


def description_dir(cfg):
    d = Path(cfg.viewer.nova2_description)
    return d if d.is_absolute() else ROOT / d


def _wax_pieces(cfg):
    """task_setups/wax_layers with several knife passes per layer (task.wax.passes > 1): one convex piece per layer and
    strip, [(name, vertices (n, 3) world mm)]; named wax_layer{i}_{k} (layer i top first, strip k in the order cut: geometry.wax_strips)."""
    t = cfg.task
    if not t.get("wax") or int(t.wax.get("passes", 1)) <= 1:
        return []
    out = []
    for i, (z0, z1) in enumerate(geometry.wax_layers(cfg)):
        for k, (a, b) in enumerate(geometry.wax_strips(cfg)):
            xy = np.array(geometry.wax_strip_outline(cfg, a + 0.1, b - 0.1,        # a hair apart: two pieces, not one
                                                     axis=geometry.wax_strip_axis(cfg)))
            out.append((f"wax_layer{i}_{k}", np.vstack([np.c_[xy, np.full(len(xy), z0)],
                                                        np.c_[xy, np.full(len(xy), z1 - 0.15)]])))
    return out


def _box_geom(name, box, group, rgba, extra=""):
    c, h = (box.lo + box.hi) / 2 * MM, np.maximum((box.hi - box.lo) / 2, 0.05) * MM
    return (f'<geom name="{name}" type="box" pos="{_fmt(c)}" size="{_fmt(h)}" rgba="{rgba}" group="{group}" '
            f'material="matte" contype="0" conaffinity="0" {extra}/>')


class Scene:
    def __init__(self, cfg):
        self.cfg = cfg
        self.geo = {a: ins.Geometry.from_config(cfg, a) for a in ARMS}
        self.overlay_arm = max(ARMS, key=lambda a: tip_error(cfg, a))
        desc = description_dir(cfg)
        urdf = desc / "nova2_robot.urdf"
        self.has_meshes = urdf.exists() and all((desc / "meshes" / f"{n}.STL").exists()
                                                for n in ("base_link", "Link1", "Link2", "Link3", "Link4", "Link5", "Link6"))
        if self.has_meshes:
            self.chain = read_urdf(urdf)
        else:                                           # same joint origins, from the vendored kinematics
            from .vendor.kinematics import _JOINTS
            self.chain = [(f"Link{i + 1}", np.array(xyz), _rpy_matrix(*rpy), np.array([0.0, 0.0, 1.0]))
                          for i, (xyz, rpy) in enumerate(_JOINTS)]
        self.xml = self._mjcf(desc)
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.qadr = {a: [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{a}_joint{i}")]
                         for i in range(1, 7)] for a in ARMS}
        self.wadr = {a: [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{a}_{n}")]
                         for n in ("roll", "pitch", "yaw")] for a in ARMS}
        self.jadr = {a: [m.jnt_qposadr[j] for j in (mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{a}_jaw{n}")
                                                    for n in "AB") if j >= 0] for a in ARMS}
        self.site = {a: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"{a}_tip") for a in ARMS}
        self.flange_body = {a: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{a}_Link6") for a in ARMS}
        self.inst_body = {a: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{a}_inst1") for a in ARMS}
        for a in ARMS:
            self.set_arm(a, cfg.arms[a].start_joints_deg)
        self.forward()

    # ------------------------------------------------------------------ MJCF
    def _arm_xml(self, arm, mesh):
        cfg = self.cfg
        T = geometry.base_pose(cfg, arm)
        out = [f'<body name="{arm}_base" pos="{_fmt(T[:3, 3] * MM)}" quat="{_fmt(_quat(T[:3, :3]))}">']
        if mesh:
            out.append(f'<geom type="mesh" mesh="base_link" material="robot" group="0" contype="0" conaffinity="0"/>')
        else:
            out.append(f'<geom type="cylinder" size="0.065 0.07" pos="0 0 0.07" material="robot" group="0" contype="0" conaffinity="0"/>')
        closes = 1
        for i, (link, xyz, R, axis) in enumerate(self.chain):
            out.append(f'<body name="{arm}_{link}" pos="{_fmt(xyz)}" quat="{_fmt(_quat(R))}">')
            out.append(f'<joint name="{arm}_joint{i + 1}" type="hinge" axis="{_fmt(axis)}" range="-6.3 6.3" limited="false"/>')
            if mesh:
                mat = "robot_dark" if link in ("Link1", "Link6") else "robot"
                out.append(f'<geom type="mesh" mesh="{link}" material="{mat}" group="0" contype="0" conaffinity="0"/>')
            elif i + 1 < len(self.chain):
                nxt = self.chain[i + 1][1]
                if np.linalg.norm(nxt) > 1e-6:
                    out.append(f'<geom type="capsule" fromto="0 0 0 {_fmt(nxt)}" size="0.045" material="robot" group="0" contype="0" conaffinity="0"/>')
                out.append('<geom type="sphere" size="0.05" material="robot_dark" group="0" contype="0" conaffinity="0"/>')
            closes += 1
        out.append(self._instrument_xml(arm))
        out.append("</body>" * closes)
        return "\n".join(out)

    def _instrument_xml(self, arm):
        """Child of Link6 (= the Nova 2 flange frame {0} of the PDF)."""
        cfg, g = self.cfg, self.geo[arm]
        I = cfg.instrument
        T = ins.T01(arm, g)
        r = I.shaft_radius * MM
        hz, hs = I.housing.z, I.housing.size
        shaft_start = hz[1] * MM
        kind = cfg.arms[arm].instrument
        e = g.e * MM
        if kind == "knife":         # flat blade along z4: thin along x4, 7 mm wide along y4, SHARP edge on the -y4 side
            tip_geoms = (f'<geom type="box" pos="0 0 {e / 2:.6f}" size="0.0006 0.0035 {e / 2:.6f}" rgba="{COLORS["knife"]}" '
                         f'group="0" contype="0" conaffinity="0"/>'       # (seen on the arm 2026-11-27); red = sharp
                         f'<geom type="box" pos="0 -0.0035 {e / 2:.6f}" size="0.0009 0.0009 {e / 2:.6f}" rgba="0.95 0.1 0.1 1" '
                         f'group="0" contype="0" conaffinity="0"/>')
        elif kind == "suction":     # task_setups/wax_layers: a straight suction nozzle along z4, open at the tip; no jaws
            tip_geoms = (f'<geom type="cylinder" fromto="0 0 0 0 0 {e:.6f}" size="0.0030" rgba="{COLORS["suction"]}" '
                         f'group="0" contype="0" conaffinity="0"/>'
                         f'<geom type="cylinder" fromto="0 0 {e - 0.0008:.6f} 0 0 {e:.6f}" size="0.0036" '
                         f'rgba="{COLORS["suction_mouth"]}" group="0" contype="0" conaffinity="0"/>')
        else:                                 # two jaws along z4, each on its own hinge about the yaw axis (set_jaw opens them)
            tip_geoms = (f'<geom type="sphere" size="0.0016" rgba="{COLORS["gripper"]}" group="0" contype="0" '
                         f'conaffinity="0"/>') + "".join(     # (the hinge pin). Drawing only: nothing is checked on the jaws
                f'<body name="{arm}_jaw{n}"><joint name="{arm}_jaw{n}" type="hinge" axis="0 1 0" limited="false"/>'
                f'<geom type="box" pos="{s * 0.0012:.6f} 0 {e / 2:.6f}" size="0.0011 0.0022 {e / 2:.6f}" '
                f'rgba="{COLORS["gripper"]}" group="0" contype="0" conaffinity="0"/></body>' for n, s in (("A", -1), ("B", 1)))
        from .housing import parts as housing_parts
        housing_geoms = "".join(      # (the measured stepped box, instrument.housing.parts; else the one box)
            f'<geom name="{arm}_housing{"" if i == 0 else i}" type="box" '
            f'pos="{_fmt((b[0::2] + b[1::2]) / 2 * MM)}" size="{_fmt((b[1::2] - b[0::2]) / 2 * MM)}" '
            f'rgba="{COLORS["housing"]}" group="0" contype="0" conaffinity="0"/>' for i, b in enumerate(housing_parts(cfg)))
        return f'''
<body name="{arm}_inst1" pos="{_fmt(T[:3, 3] * MM)}" quat="{_fmt(_quat(T[:3, :3]))}">
  {housing_geoms}
  <body name="{arm}_roll">
    <joint name="{arm}_roll" type="hinge" axis="0 0 1" limited="false"/>
    <geom name="{arm}_shaft" type="cylinder" fromto="0 0 {shaft_start:.6f} 0 0 {g.c * MM:.6f}" size="{r:.6f}" rgba="{COLORS["shaft"]}" group="0" contype="0" conaffinity="0"/>
    <body name="{arm}_pitch" pos="0 0 {g.c * MM:.6f}">
      <joint name="{arm}_pitch" type="hinge" axis="1 0 0" limited="false"/>
      <geom type="capsule" fromto="0 0 0 0 0 {g.d * MM:.6f}" size="{r * 0.8:.6f}" rgba="{COLORS["wrist"]}" group="0" contype="0" conaffinity="0"/>
      <body name="{arm}_yaw" pos="0 0 {g.d * MM:.6f}">
        <joint name="{arm}_yaw" type="hinge" axis="0 1 0" limited="false"/>
        {tip_geoms}
        <site name="{arm}_tip" pos="0 0 {e:.6f}" size="0.002" rgba="1 0 0 1" group="0"/>
      </body>
    </body>
  </body>
</body>'''

    def _rig_xml(self):
        cfg, t = self.cfg, self.cfg.task
        G = GROUP["setup"]
        g = []
        # sponge table (corner at O, top at z = 0) on four legs, and a stand under each robot, down to the floor
        tx, ty = t.table.size_xy
        floor = -t.table.height
        y0 = min(0.0, t.sponge.center_xy[1] - t.sponge.size_xy[1] / 2 - 60.0)   # 2026-12-11 (drawing only): the sponge now lies in front of y = 0
        g.append(_box_geom("table_top", geometry.Box([0, y0, -25], [tx, ty, 0]), G, COLORS["table_top"]))
        for i, (x, y) in enumerate(((25, 25), (tx - 25, 25), (25, ty - 25), (tx - 25, ty - 25))):
            g.append(_box_geom(f"table_leg{i}", geometry.Box([x - 15, y - 15, floor], [x + 15, y + 15, -25]), G, COLORS["leg"]))
        for arm in ARMS:
            c = geometry.base_pose(cfg, arm)[:3, 3]
            g.append(_box_geom(f"{arm}_stand", geometry.Box([c[0] - 110, c[1] - 110, floor], [c[0] + 110, c[1] + 110, c[2]]),
                               G, COLORS["table_top"]))
        sp = t.sponge
        cx, cy = sp.center_xy
        hx, hy = sp.size_xy[0] / 2, sp.size_xy[1] / 2
        for name, layer in (sorted(sp.layers.items(), key=lambda kv: kv[1]["from"])     # orange on top, yellow below
                            if not t.get("rope_box") else ()):           # task_setups/rope: the clear box stands there
            b = geometry.Box([cx - hx, cy - hy, sp.top_z - layer["to"]], [cx + hx, cy + hy, sp.top_z - layer["from"]])
            g.append(_box_geom(f"sponge_{name}", b, G, COLORS.get(name, "0.9 0.9 0.5 1")))
        for b in geometry.frame_boxes(cfg):
            g.append(_box_geom(b.name.replace(" ", "_"), b, G, COLORS["frame"]))
        box_walls = {b.name for b in geometry.rope_box_walls(cfg)}
        for b in geometry.platform_boxes(cfg):                         # 2026-11-25: the load-cell plate behind the sponge
            g.append(_box_geom("platform_" + b.name.replace(" ", "_"), b, G,
                               COLORS["clear_box"] if b.name in box_walls else COLORS["frame"]))
        if t.get("wax"):                                               # task_setups/wax_layers: the wax cylinder,
            (wx, wy), wr = t.wax.center_xy, float(t.wax.radius)          # one cylinder per layer (top first)
            for name, v in _wax_pieces(cfg):                          # several passes: a piece per layer and strip
                c = v.mean(axis=0)
                g.append(f'<geom name="{name}" type="mesh" mesh="{name}" pos="{_fmt(c * MM)}" rgba="{COLORS["wax"]}" '
                         f'material="matte" group="{G}" contype="0" conaffinity="0"/>')
            for i, (z0, z1) in enumerate([] if _wax_pieces(cfg) else geometry.wax_layers(cfg)):
                g.append(f'<geom name="wax_layer{i}" type="cylinder" fromto="{_fmt(np.array([wx, wy, z0]) * MM)} '
                         f'{_fmt(np.array([wx, wy, z1 - 0.15]) * MM)}" size="{wr * MM:.6f}" rgba="{COLORS["wax"]}" '
                         f'material="matte" group="{G}" contype="0" conaffinity="0"/>')
            base = geometry.wax_base(cfg)                              # the wax left on the stand (not removed)
            if base is not None:
                g.append(f'<geom name="wax_base" type="cylinder" fromto="{_fmt(np.array([wx, wy, base[0]]) * MM)} '
                         f'{_fmt(np.array([wx, wy, base[1] - 0.15]) * MM)}" size="{wr * MM:.6f}" '
                         f'rgba="{COLORS["wax"]}" material="matte" group="{G}" contype="0" conaffinity="0"/>')
            stand = geometry.wax_stand(cfg)                            # its solid stand
            if stand is not None:
                g.append(_box_geom("wax_stand", stand, G, COLORS["lc_bar"]))
        block = geometry.rope_block(cfg)                               # task_setups/rope_cut: the clear silicone block
        if block is not None:
            g.append(_box_geom("silicone_block", block, G, COLORS["clear_box"]))
        rope = geometry.rope_points(cfg)                               # task_setups/rope: the black rope in the box
        for k in range(len(rope) - 1):
            g.append(f'<geom name="rope{k}" type="capsule" fromto="{_fmt(rope[k] * MM)} {_fmt(rope[k + 1] * MM)}" '
                     f'size="{float(t.rope_box.rope.radius) * MM:.6f}" rgba="{COLORS["rope"]}" material="matte" '
                     f'group="{G}" contype="0" conaffinity="0"/>')
        tube = geometry.tube_points(cfg)                               # task_setups/tube_cut: the tube on the block
        if tube:
            g.append(f'<geom name="tube0" type="capsule" fromto="{_fmt(tube[0] * MM)} {_fmt(tube[1] * MM)}" '
                     f'size="{float(t.tube.radius) * MM:.6f}" rgba="{COLORS["tube"]}" material="matte" '
                     f'group="{G}" contype="0" conaffinity="0"/>')
        lc = t.load_cells
        for b in geometry.load_cell_boxes(cfg, exposed=False):        # housing (lower part) + bar (top 10 mm)
            n = b.name.replace(" ", "_")
            housing = geometry.Box(b.lo, [b.hi[0], b.hi[1], lc.bar_top_z - lc.bar_thickness])
            bar = geometry.Box([b.lo[0], b.lo[1], lc.bar_top_z - lc.bar_thickness], b.hi)
            g.append(_box_geom(f"{n}_housing", housing, G, COLORS["lc_housing"]))
            g.append(_box_geom(f"{n}_bar", bar, G, COLORS["lc_bar"]))
        p = t.camera_pole
        px, py = p.center_xy
        h = p.plate / 2
        g.append(_box_geom("pole_plate", geometry.Box([px - h, py - h, 0], [px + h, py + h, 8]), G, COLORS["pole"]))
        g.append(f'<geom name="camera_pole" type="cylinder" fromto="{_fmt(np.array([px, py, p.z[0]]) * MM)} '
                 f'{_fmt(np.array([px, py, p.z[1]]) * MM)}" size="{p.radius * MM:.6f}" rgba="{COLORS["pole"]}" '
                 f'material="matte" group="{G}" contype="0" conaffinity="0"/>')
        for o in geometry.obstacles(cfg):                              # T9: the pencil (a yellow rod)
            g.append(f'<geom name="{o["name"].replace(" ", "_")}" type="cylinder" fromto="{_fmt(o["seg"][0] * MM)} '
                     f'{_fmt(o["seg"][1] * MM)}" size="{o["radius"] * MM:.6f}" rgba="{COLORS["obstacle"]}" '
                     f'material="matte" group="{G}" contype="0" conaffinity="0"/>')
        cam = t.camera
        cpos, R = geometry.camera_pose(cfg)
        top = cpos + [0.0, 0.0, cam.size[2] / 2]                      # top of the body (approx., it is tilted)
        g.append(f'<geom name="camera_arm" type="capsule" fromto="{_fmt(np.array([px, py, cam.arm_z]) * MM)} '
                 f'{_fmt(np.array([cpos[0], cpos[1], cam.arm_z]) * MM)}" size="0.006" rgba="{COLORS["pole"]}" '
                 f'material="matte" group="{G}" contype="0" conaffinity="0"/>')
        if cam.arm_z > top[2]:
            g.append(f'<geom name="camera_mount" type="capsule" fromto="{_fmt(np.array([cpos[0], cpos[1], cam.arm_z]) * MM)} '
                     f'{_fmt(top * MM)}" size="0.005" rgba="{COLORS["pole"]}" material="matte" group="{G}" contype="0" conaffinity="0"/>')
        q = _fmt(_quat(R))
        g.append(f'<geom name="camera" type="box" pos="{_fmt(cpos * MM)}" quat="{q}" size="{_fmt(np.array(cam.size) / 2 * MM)}" '
                 f'rgba="{COLORS["camera"]}" material="matte" group="{G}" contype="0" conaffinity="0"/>')
        lens = cpos - R[:, 2] * (cam.size[2] / 2 + 4)                 # just outside the front face
        g.append(f'<camera name="depth_camera" pos="{_fmt(lens * MM)}" quat="{q}" fovy="58"/>')
        return "\n".join(g)

    def _overlay_xml(self):
        """Inflated keep-outs of the arm with the larger allowance (both, while both TCPs are CAD), workspace, zones."""
        g = []
        w = geometry.build_world(self.cfg, self.overlay_arm)
        for k, b in enumerate(w.avoid):
            g.append(_box_geom(f"avoid_{k}", b, GROUP["keepout"], COLORS["keepout"]))
        g.append(_box_geom("workspace", w.workspace, GROUP["workspace"], COLORS["workspace"]))
        g.append(_box_geom("slow_zone", w.zones[1].true_box, GROUP["zones"], COLORS["slow"]))
        g.append(_box_geom("sponge_zone", w.zones[0].true_box, GROUP["zones"], COLORS["sponge_zone"]))
        if (self.cfg.get("rcm") or {}).get("enabled"):            # task_setups/rcm: each pivot point and its 5 mm disc
            from .arm import Arm
            r = float(self.cfg.rcm.lateral_max)
            for a in ARMS:
                c = np.asarray(self.cfg.rcm.arms[a].port, float) * MM
                d0 = Arm(self.cfg, a).pivot.d0                     # (the planning frame is world-aligned)
                g.append(f'<geom name="pivot_{a}" type="sphere" pos="{_fmt(c)}" size="{1.5 * MM:.5f}" '
                         f'rgba="{COLORS["pivot"]}" group="{GROUP["zones"]}" contype="0" conaffinity="0"/>')
                g.append(f'<geom name="pivot_disc_{a}" type="cylinder" pos="{_fmt(c)}" size="{r * MM:.5f} {0.3 * MM:.5f}" '
                         f'zaxis="{_fmt(d0)}" rgba="{COLORS["pivot_disc"]}" group="{GROUP["zones"]}" contype="0" conaffinity="0"/>')
        return "\n".join(g)

    def _mjcf(self, desc):
        mesh = self.has_meshes
        assets = ""
        if mesh:
            assets = "\n".join(f'<mesh name="{n}" file="{desc / "meshes" / (n + ".STL")}"/>'
                               for n in ("base_link", "Link1", "Link2", "Link3", "Link4", "Link5", "Link6"))
        assets += "\n".join(f'<mesh name="{n}" vertex="{" ".join(_fmt((x - v.mean(axis=0)) * MM) for x in v)}"/>'
                             for n, v in _wax_pieces(self.cfg))         # (vertices about the piece's centre: its geom pos)
        return f'''<mujoco model="nova2_davinci_scots">
<compiler angle="radian"/>
<option gravity="0 0 0"/>
<visual>
  <global offwidth="{max(1920, self.cfg.viewer.width)}" offheight="{max(1080, self.cfg.viewer.height)}" azimuth="-120" elevation="-25"/>
  <quality shadowsize="4096" offsamples="8"/>
  <headlight ambient="0.32 0.32 0.32" diffuse="0.38 0.38 0.38" specular="0.05 0.05 0.05"/>
  <map znear="0.005" zfar="20"/>
</visual>
<asset>
  <texture name="grid" type="2d" builtin="checker" rgb1="0.95 0.95 0.94" rgb2="0.86 0.86 0.85" width="512" height="512" mark="edge" markrgb="0.75 0.75 0.75"/>
  <material name="table" texture="grid" texrepeat="12 12" reflectance="0.0" emission="0.0" specular="0" shininess="0"/>
  <material name="matte" specular="0" shininess="0"/>
  <material name="robot" rgba="{COLORS["robot"]}" specular="0.3" shininess="0.4"/>
  <material name="robot_dark" rgba="{COLORS["robot_dark"]}" specular="0.3" shininess="0.4"/>
  <texture name="sky" type="skybox" builtin="gradient" rgb1="0.97 0.98 1.0" rgb2="0.80 0.84 0.90" width="256" height="256"/>
  {assets}
</asset>
<worldbody>
  <light name="key" pos="0.8 -0.6 2.0" dir="-0.25 0.35 -1" diffuse="0.40 0.40 0.40" castshadow="true"/>
  <light name="fill" pos="0.26 -1.5 1.2" dir="0 0.8 -0.5" diffuse="0.25 0.25 0.25" castshadow="false"/>
  <geom name="floor" type="plane" pos="0.26 0.3 {-self.cfg.task.table.height * MM:.6f}" size="1.6 1.4 0.01" material="table" group="{GROUP["setup"]}" contype="0" conaffinity="0"/>
  {self._rig_xml()}
  {self._overlay_xml()}
  {self._arm_xml("right", mesh)}
  {self._arm_xml("left", mesh)}
</worldbody>
</mujoco>'''

    # ------------------------------------------------------------------ pose
    def set_arm(self, arm, q_deg, theta_rad=(0.0, 0.0, 0.0)):
        self.data.qpos[self.qadr[arm]] = np.radians(np.asarray(q_deg, float))
        self.data.qpos[self.wadr[arm]] = np.asarray(theta_rad, float)

    def set_jaw(self, arm, open_pct, full_deg=30.0):
        """Draw the jaws open_pct open (100 = each jaw full_deg from the tool axis: an estimate, the real opening
        angle is not measured). No effect on an instrument without jaws (the knife)."""
        if len(self.jadr[arm]) == 2:
            a = np.radians(full_deg) * float(np.clip(open_pct, 0.0, 100.0)) / 100.0
            self.data.qpos[self.jadr[arm]] = [-a, a]

    def forward(self):
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_camlight(self.model, self.data)                  # model cameras (depth_camera) follow

    def tip(self, arm):
        return self.data.site_xpos[self.site[arm]] / MM

    def flange(self, arm):
        """Flange (Link6) pose, world frame, mm."""
        T = np.eye(4)
        b = self.flange_body[arm]
        T[:3, :3] = self.data.xmat[b].reshape(3, 3)
        T[:3, 3] = self.data.xpos[b] / MM
        return T

    def shaft(self, arm):
        """(tip, housing end) of the exposed shaft, world frame, mm."""
        b = self.inst_body[arm]
        R, p = self.data.xmat[b].reshape(3, 3), self.data.xpos[b] / MM
        return self.tip(arm), p + R[:, 2] * self.cfg.instrument.housing.z[1]

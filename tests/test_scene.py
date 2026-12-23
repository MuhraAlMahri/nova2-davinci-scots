"""Block 2: the MuJoCo scene places the arms and instrument tips exactly like the kinematics used for planning."""

import numpy as np
import pytest

from nova2scots import config, geometry, instrument as ins
from nova2scots.arm import Arm
from nova2scots.clearance import clearances, segment_closest
from nova2scots.vendor import kinematics as kin

mjscene = pytest.importorskip("nova2scots.mjscene")


@pytest.fixture(scope="module")
def cfg():
    return config.load()


@pytest.fixture(scope="module", params=["meshes", "simple"])
def scene(request, cfg):
    c = config.load()
    if request.param == "simple":
        c.viewer["nova2_description"] = "/nonexistent"          # fallback: links drawn as capsules
    elif not (mjscene.description_dir(c) / "nova2_robot.urdf").exists():
        pytest.skip("Nova 2 meshes not fetched (scripts/setup_assets.sh)")
    return mjscene.Scene(c)


@pytest.mark.parametrize("arm", ins.ARMS)
def test_flange_and_tip_match_kinematics(cfg, scene, arm):
    rng = np.random.default_rng(5)
    for _ in range(20):
        q = np.array(cfg.arms[arm].start_joints_deg) + rng.uniform(-30, 30, 6)
        theta = rng.uniform(-1.0, 1.0, 3)
        scene.set_arm(arm, q, theta)
        scene.forward()
        T = geometry.base_pose(cfg, arm) @ kin.flange_pose(q)
        assert np.allclose(scene.flange(arm), T, atol=1e-6)
        tip = (T @ ins.flange_to_tip(arm, scene.geo[arm], theta))[:3, 3]
        assert np.linalg.norm(scene.tip(arm) - tip) < 1e-4                      # mm
        assert np.allclose(scene.tip(arm), geometry.base_pose(cfg, arm)[:3, 3] + Arm(cfg, arm).tip(q, theta), atol=1e-4)


@pytest.mark.parametrize("arm", ins.ARMS)
def test_swap_starts_and_goals_reachable_with_held_orientation(cfg, arm):
    a = Arm(cfg, arm)
    base = geometry.base_pose(cfg, arm)[:3, 3]
    for key in ("start", "goal"):
        p = np.array(cfg.tasks.swap[f"{key}_{arm}"], float) - base
        q = a.ik(p, a.q_start)
        assert q is not None
        assert np.linalg.norm(a.tip(q) - p) < 0.01
        R = kin.flange_pose(q)[:3, :3]
        assert np.allclose(R, a.R_flange, atol=1e-4)                             # tool orientation held


def test_shaft_segment_is_on_the_instrument_axis(cfg, scene):
    for arm in ins.ARMS:
        scene.set_arm(arm, cfg.arms[arm].start_joints_deg)
    scene.forward()
    for arm in ins.ARMS:
        tip, end = scene.shaft(arm)
        g = scene.geo[arm]
        I = cfg.instrument
        assert np.linalg.norm(end - tip) == pytest.approx(g.c + g.d + g.e - I.housing.z[1], abs=1e-6)
        a = Arm(cfg, arm)
        q = np.array(cfg.arms[arm].start_joints_deg)
        off = geometry.base_pose(cfg, arm)[:3, 3]
        t2, e2 = a.shaft(q)
        assert np.allclose(tip, t2 + off, atol=1e-4) and np.allclose(end, e2 + off, atol=1e-4)


def test_segment_closest_and_clearances(cfg):
    d, c1, c2 = segment_closest([0, 0, 0], [10, 0, 0], [5, 3, -1], [5, 3, 1])
    assert d == pytest.approx(3.0) and np.allclose(c1, [5, 0, 0]) and np.allclose(c2, [5, 3, 0])
    tips = {a: np.array(cfg.tasks.swap[f"start_{a}"], float) for a in ("right", "left")}   # same height (z 140)
    gap = float(np.linalg.norm(tips["right"] - tips["left"]))
    shafts = {a: (tips[a], tips[a] + [0, 0, 300.0]) for a in tips}
    c = clearances(cfg, tips, shafts)
    assert c["tip_tip"] == pytest.approx(gap)
    assert c["shaft_shaft"] == pytest.approx(gap - 2 * cfg.instrument.shaft_radius)
    f = cfg.task.frame                                                           # back bar: y from (back - rim), z up to the plate top
    if not f.get("present", True):                                               # 2026-11-19: no frame; the depth floor
        assert c["keepout"]["right"]["depth limit"] == pytest.approx(tips["right"][2] - (cfg.task.sponge.top_z - cfg.task.sponge.d_max))
        return
    back_lo = f.origin_xy[1] + f.outer_xy[1] - f.rim
    assert c["keepout"]["right"]["frame back"] == pytest.approx(np.hypot(back_lo - tips["right"][1], tips["right"][2] - f.plate_z[1]))


def test_tbd_entries_are_listed(cfg):
    keys = [k for _, k, _ in config.tbd_entries()]
    for key in ("task.frame.rim", "task.camera.size", "timing.tau"):
        assert key in keys


def test_measured_rig_geometry(cfg):
    """Ruler measurements (2026-11-13): frame, sponge on the load cells, load-cell keep-outs, camera aimed at the sponge."""
    w = geometry.build_world(cfg)
    names = [b.name for b in w.keepouts]
    assert not any("clamp" in n for n in names)
    if cfg.task.frame.get("present", True):                                    # (the frame and its load cells were removed
        sp = geometry.Box([326.5, 242.7, 36], [410.5, 312.7, 56])                   # sponge 8.4 x 7 x 2 cm at the touch, bottom z 36
        f = cfg.task.frame
        for b in geometry.load_cell_boxes(cfg):                                      # exposed parts: sponge edge -> plate edge
            assert b.hi[2] == 36.0 and b.lo[2] == 22.0
            assert np.all(b.lo[:2] >= f.origin_xy) and np.all(b.hi[:2] <= np.add(f.origin_xy, f.outer_xy))
            overlap = np.minimum(b.hi, sp.hi) - np.maximum(b.lo, sp.lo)
            assert np.any(overlap <= 1e-9)                                           # not under the sponge
        f = cfg.task.frame
        sp_c, w = np.asarray(cfg.task.sponge.center_xy), geometry.frame_inner(cfg)              # measured (touch), not
        assert np.all(sp_c - np.asarray(cfg.task.sponge.size_xy) / 2 >= w.lo[:2]) and np.all(  # assumed centred: inside
            sp_c + np.asarray(cfg.task.sponge.size_xy) / 2 <= w.hi[:2])                         # the window
    else:                                                                       # 2026-11-19: the sponge lies on the table)
        assert not geometry.load_cell_boxes(cfg)
    centre, R = geometry.camera_pose(cfg)
    aim = np.asarray(cfg.task.camera.look_at) - centre
    assert np.allclose(-R[:, 2], aim / np.linalg.norm(aim)) and np.allclose(R.T @ R, np.eye(3))
    assert centre[2] - cfg.task.camera.size[2] / 2 == pytest.approx(cfg.task.camera.underside_z)
    assert np.hypot(*(centre[:2] - cfg.task.camera_pole.center_xy)) == pytest.approx(cfg.task.camera.offset)
    left, right = geometry.base_pose(cfg, "left")[:3, 3], geometry.base_pose(cfg, "right")[:3, 3]
    assert np.allclose(left[:2], cfg.robots.left_base_xy) and np.allclose(right[:2], cfg.robots.right_base_xy)
    assert abs(np.linalg.norm(left[:2] - right[:2]) - cfg.robots.base_distance) < 15.0   # registered vs ruler (987)


@pytest.mark.xfail(strict=True, reason="known conflict (config robots.right_base_xy, 2026-11-11): on the knife-left setup "
                   "the measured tip -> O distances need bases at y ~ 465, where the swap is unreachable; the estimate "
                   "575 plans but is 40-59 mm off. Registration (teach_points.py) settles it: then remove this marker")
def test_sanity_checks_in_teleop_start_pose(cfg):
    """The hand-measured tip -> O distances fit the model in the teleop start pose."""
    sc = cfg.sanity_checks
    for arm, key in (("right", "knife_tip_to_O"), ("left", "gripper_tip_to_O")):
        tip = geometry.base_pose(cfg, arm)[:3, 3] + Arm(cfg, arm).tip(Arm(cfg, arm).q_start)
        assert abs(np.linalg.norm(tip) - sc[key]) <= sc.tolerance


def test_nothing_but_load_cells_above_the_plate(cfg):
    """The frame is a flat 3.2 cm plate; the load cells (bars in the window, z <= 36) stay below the sponge top."""
    setup = geometry.frame_boxes(cfg) + geometry.load_cell_boxes(cfg, exposed=False)
    if not cfg.task.frame.get("present", True):                                  # 2026-11-19: sponge on the table
        assert setup == [] and cfg.task.sponge.top_z == cfg.task.sponge.thickness
        return
    assert max(b.hi[2] for b in setup) == 36.0 < cfg.task.sponge.top_z
    assert all(b.hi[2] <= 32.0 for b in geometry.frame_boxes(cfg))


def test_no_certified_depth_keeps_tips_out_of_the_sponge(cfg):
    """20 mm sponge with CAD tips: no cutting depth is certified, and the inflated depth limit then covers the
    sponge top (the tip cannot enter it); validation warns instead of stopping the swap."""
    from nova2scots import config as C
    notes = C.validate(cfg)
    for arm in ("right", "left"):
        d = C.derived(cfg, arm)
        if d.usable_depth <= 0:
            assert any(n.startswith(arm) for n in notes)
            depth = [b for b in geometry.build_world(cfg, arm).avoid if b.name == "depth limit"][0]
            assert depth.hi[2] >= cfg.task.sponge.top_z
    bad = C.Node(cfg); bad.task = C.Node(cfg.task); bad.task.sponge = C.Node(cfg.task.sponge)
    bad.task.sponge.d_max = cfg.task.sponge.thickness - 2.0
    with pytest.raises(ValueError):
        C.validate(bad)

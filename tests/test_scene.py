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
    tips = {a: np.array(cfg.tasks.swap[f"start_{a}"], float) for a in ("right", "left")}   # 90 mm apart in x, y 325
    shafts = {a: (tips[a], tips[a] + [0, 0, 300.0]) for a in tips}
    c = clearances(cfg, tips, shafts)
    assert c["tip_tip"] == pytest.approx(90.0)
    assert c["shaft_shaft"] == pytest.approx(90.0 - 2 * cfg.instrument.shaft_radius)
    assert c["keepout"]["right"]["frame back"] == pytest.approx(np.hypot(350 - tips["right"][1], tips["right"][2] - 30))


def test_tbd_entries_are_listed(cfg):
    keys = [k for _, k, _ in config.tbd_entries()]
    for key in ("task.frame.rim", "robots.right_base_xy", "task.camera.underside_z", "timing.tau"):
        assert key in keys


def test_measured_rig_geometry(cfg):
    """Nov 2026 measurements: frame, sponge on the load cells, load-cell keep-outs, camera aimed at the sponge."""
    w = geometry.build_world(cfg)
    names = [b.name for b in w.keepouts]
    assert not any("clamp" in n for n in names)
    sp = geometry.Box([220, 235, 60], [300, 305, 90])                           # sponge 8 x 7 x 3 cm, bottom z 60
    f = cfg.task.frame
    for b in geometry.load_cell_boxes(cfg):                                      # exposed parts: sponge edge -> plate edge
        assert b.hi[2] == 60.0 and b.lo[2] == 30.0
        assert np.all(b.lo[:2] >= f.origin_xy) and np.all(b.hi[:2] <= np.add(f.origin_xy, f.outer_xy))
        overlap = np.minimum(b.hi, sp.hi) - np.maximum(b.lo, sp.lo)
        assert np.any(overlap <= 1e-9)                                           # not under the sponge
    f = cfg.task.frame
    assert (f.origin_xy[0] + f.outer_xy[0] / 2, f.origin_xy[1] + f.outer_xy[1] / 2) == tuple(cfg.task.sponge.center_xy)
    centre, R = geometry.camera_pose(cfg)
    aim = np.asarray(cfg.task.camera.look_at) - centre
    assert np.allclose(-R[:, 2], aim / np.linalg.norm(aim)) and np.allclose(R.T @ R, np.eye(3))
    assert centre[2] - cfg.task.camera.size[2] / 2 == pytest.approx(cfg.task.camera.underside_z)
    assert np.hypot(*(centre[:2] - cfg.task.camera_pole.center_xy)) == pytest.approx(cfg.task.camera.offset)
    assert np.allclose(geometry.base_pose(cfg, "left")[:3, 3] - geometry.base_pose(cfg, "right")[:3, 3], [980, 0, 0])


@pytest.mark.xfail(strict=True, reason="known conflict (config robots.right_base_xy, 2026-11-11): on the knife-left rig "
                   "the measured tip -> O distances need bases at y ~ 465, where the swap is unreachable; the estimate "
                   "575 plans but is 40-59 mm off. Registration (teach_points.py) settles it: then remove this marker")
def test_sanity_checks_in_teleop_start_pose(cfg):
    """The hand-measured tip -> O distances fit the model in the teleop start pose."""
    sc = cfg.sanity_checks
    for arm, key in (("right", "knife_tip_to_O"), ("left", "gripper_tip_to_O")):
        tip = geometry.base_pose(cfg, arm)[:3, 3] + Arm(cfg, arm).tip(Arm(cfg, arm).q_start)
        assert abs(np.linalg.norm(tip) - sc[key]) <= sc.tolerance


def test_nothing_but_load_cells_above_the_plate(cfg):
    """The frame is a flat 3 cm plate: below the sponge top only the load cells (z <= 60) rise above z = 30."""
    rig = geometry.frame_boxes(cfg) + geometry.load_cell_boxes(cfg, exposed=False)
    assert max(b.hi[2] for b in rig) == 60.0 < cfg.task.sponge.top_z
    assert all(b.hi[2] <= 30.0 for b in geometry.frame_boxes(cfg))

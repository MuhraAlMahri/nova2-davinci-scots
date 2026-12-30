"""Task setup tube_cut (task_setups/tube_cut, layout 2026-12-30): an 18 mm tube held down on a silicone block's top (no
free end). The knife cuts along both sides of it (cut A from the grip's end, cut B from the far end); during cut B the
gripper moves once to a backup point near the far end; after the cutting it goes back onto the start and pulls the
tube up. Nothing is lifted before the cutting is done, and the knife cuts only while the gripper holds the tube."""

import numpy as np
import pytest

from nova2scots import config, geometry, routes

SETUP = "task_setups/tube_cut/params_tube_cut.yaml"


@pytest.fixture(scope="module")
def cfg():
    return config.for_task(config.load_setup(SETUP), "tube_cut")


@pytest.fixture(scope="module")
def route(cfg):
    return routes.build_routes(cfg, cfg.tasks.tube_cut, None)


def test_block_under_the_whole_tube(cfg):
    block = geometry.rope_block(cfg)
    assert block is not None and geometry.rope_points(cfg) == []          # the rope_cut block, no rope
    start, far = geometry.tube_points(cfg)
    assert start[0] == far[0] and start[1] < far[1]                       # front to back, start at the front
    assert np.all(block.lo[:2] < start[:2]) and np.all(far[:2] < block.hi[:2])   # held down: no free end
    r = cfg.task.tube.radius
    assert r == 9.0 and block.lo[2] < cfg.task.tube.z - r < block.hi[2] < cfg.task.tube.z   # sunk into its top
    names = {b.name for b in geometry.build_world(cfg, "right").keepouts}
    assert "silicone block" not in names and not any("tube" in n for n in names)   # cut material, not keep-outs


def test_two_cuts_one_each_side_from_different_ends(cfg, route):
    r, info = route
    k = [np.asarray(p, float) for p in cfg.tasks.tube_cut.cut.targets]
    x, rad = cfg.task.tube.ends[0][0], cfg.task.tube.radius
    start, far = geometry.tube_points(cfg)
    assert np.isclose(x - k[0][0], rad + 20.0) and np.isclose(k[2][0] - x, rad + 20.0)   # 20 mm from its sides
    assert k[0][0] == k[1][0] and k[2][0] == k[3][0]                      # along the tube
    assert k[0][1] < start[1] and k[1][1] > far[1]                        # cut A from the grip's end to the far end
    assert k[2][1] > far[1] and k[3][1] < start[1]                        # cut B from the far end toward the grip
    assert all(p[2] == k[0][2] < cfg.task.tube.z - rad for p in k)        # under the tube's bottom
    kn = r["right"][1]
    assert [w.stroke for w in kn] == [None, 0, None, None, 1, None, None]
    assert all(kn[i].straight and kn[i].contact for i in (1, 4)) and all(w.step == 0.75 for w in kn[:6])
    for i in (2, 5):                                                      # out of each slot straight up first
        assert np.allclose(kn[i].p[:2], kn[i - 1].p[:2]) and kn[i].p[2] > cfg.task.rope_box.z[1]
    assert np.allclose(kn[-1].p, np.round(cfg.tasks.tube_cut.start_right))   # back where it started


def test_one_regrasp_then_back_to_the_tip_and_the_lift_last(cfg, route):
    """2026-12-30 (user): the gripper may move to a backup point on the tube once (no cutting without support); no lift
    before the cutting is done; then back at the tip, and lift it."""
    r, info = route
    g = cfg.tasks.tube_cut.grasp
    S, Bk, g2 = (np.round(np.asarray(v, float)) for v in (g.point, g.regrasp, g.lift_to))
    grip = r["left"][1]
    holds = [w for w in grip if w.hold is not None]
    assert [h.p.tolist() for h in holds] == [S.tolist(), Bk.tolist()] and all(h.contact for h in holds)
    assert holds[0].leave[:2] == ("rest", 1) and np.allclose(holds[0].leave[2], g.regrasp)   # during cut B
    assert holds[1].leave[:2] == ("done", 1) and np.allclose(holds[1].leave[2], g.point)     # after it
    closes = [w for w in grip if w.jaw == 0.0]
    assert [w.p.tolist() for w in closes] == [S.tolist(), Bk.tolist(), S.tolist()]   # the start, backup, start again
    i_last = grip.index(closes[-1])
    assert all(w.p[2] <= S[2] + g.regrasp_up + 1 for w in grip[:i_last])  # nothing higher than off the tube before
    assert np.allclose(grip[-1].p, g2) and np.allclose(grip[-2].p, g2)    # the pull up, last
    assert g2[2] > S[2] + 50 and g2[1] > S[1]


def test_open_jaws_go_up_off_the_tube(cfg, route):
    g = cfg.tasks.tube_cut.grasp
    up = np.array([0.0, 0.0, g.regrasp_up])
    grip = route[0]["left"][1]
    pts = [w.p.tolist() for w in grip]
    for p in (np.round(np.asarray(g.point, float) + up), np.round(np.asarray(g.regrasp, float) + up)):
        assert p.tolist() in pts


def test_only_target_points(cfg, route):
    r, info = route
    t = cfg.tasks.tube_cut
    for key in ("handover", "park", "in_mm", "over_z"):
        assert key not in t.cut
    assert not any(w.sync for w in r["right"][1] + r["left"][1])

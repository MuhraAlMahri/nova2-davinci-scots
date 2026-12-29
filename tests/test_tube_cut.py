"""Task setup tube_cut (task_setups/tube_cut, user 2026-12-21/22, layout 2026-12-29): a tube lying front to back on a
silicone block's top, its start hanging free off the block's front. The gripper lifts that free end and holds it while
the knife cuts along both sides of the tube under it (the tools never swap places), then pulls the tube up."""

import numpy as np
import pytest

from nova2scots import config, geometry, routes, tools
from nova2scots.tube_anim import TubeAnimation

SETUP = "task_setups/tube_cut/params_tube_cut.yaml"


@pytest.fixture(scope="module")
def cfg():
    return config.for_task(config.load_setup(SETUP), "tube_cut")


@pytest.fixture(scope="module")
def route(cfg):
    return routes.build_routes(cfg, cfg.tasks.tube_cut, None)


def test_block_without_rope_and_the_tube_on_top(cfg):
    block = geometry.rope_block(cfg)
    assert block is not None and geometry.rope_points(cfg) == []          # the rope_cut block, no rope
    start, far = geometry.tube_points(cfg)
    assert start[2] == far[2] == block.hi[2]                              # lying on the top, half sunk
    assert start[0] == far[0] and start[1] < far[1]                       # front to back, start at the front
    assert block.lo[0] < start[0] < block.hi[0] and np.all(far[:2] < block.hi[:2])   # (its start free off the front)
    assert cfg.task.tube.radius == 4.0                                    # 8 mm: half of it sticks out
    names = {b.name for b in geometry.build_world(cfg, "right").keepouts}
    assert "silicone block" not in names and not any("tube" in n for n in names)   # cut material, not keep-outs


def _cut_points(cfg):
    return [np.round(np.asarray(p, float)) for p in cfg.tasks.tube_cut.cut.targets]


def test_the_knife_never_cuts_without_the_gripper_holding_the_tube(cfg, route):
    """2026-12-29 (user: the tools never swap places): the gripper grips the tube's free start, lifts it and holds it
    there while the knife makes both cuts; it lets go of that hold only once the knife has finished the last cut."""
    r, info = route
    g = cfg.tasks.tube_cut.grasp
    kn, grip = r["right"][1], r["left"][1]
    assert [w.stroke for w in kn] == [None, None, 0, None, 1, None] and all(w.contact for w in kn[2:5:2])
    holds = [w for w in grip if w.hold is not None]
    assert len(holds) == 1                                                # one hold for both cuts: no swapping
    up = np.round(np.asarray(g.point, float) + [0.0, 0.0, g.lift_hold])
    assert np.allclose(holds[0].p, up) and holds[0].contact
    assert holds[0].leave[:2] == ("done", 1) and np.allclose(holds[0].leave[2], np.round(g.lift_to))
    closed = next(w for w in grip if w.jaw == 0.0)
    assert np.allclose(closed.p, np.round(g.point)) and closed.dwell > 0  # jaws closed on the tube's start first
    # the knife waits at its start until the tube is lifted, and goes back there after its last cut
    assert kn[0].after == "lifted" and [w.mark for w in grip if w.mark] == ["lifted"]
    assert np.allclose(kn[0].p, np.round(cfg.tasks.tube_cut.start_right))
    assert np.allclose(kn[-1].p, np.round(cfg.tasks.tube_cut.start_right))


def test_only_target_points(cfg, route):
    """2026-12-22 (user): the knife has only each cut's start and end (and its own start); the gripper the tube's
    start, its lifted hold and target 2 (with the jaws' actions there)."""
    r, info = route
    t = cfg.tasks.tube_cut
    for key in ("handover", "park", "in_mm", "over_z"):
        assert key not in t.cut
    cuts = [w.p.tolist() for w in r["right"][1][1:-1]]
    assert cuts == [p.tolist() for p in _cut_points(cfg)]
    assert np.allclose(r["right"][1][-1].p, np.round(t.goal_right))
    g = t.grasp
    keep = [np.round(g.point), np.round(np.asarray(g.point, float) + [0, 0, g.lift_hold]), np.round(g.lift_to)]
    assert all(any(np.allclose(w.p, x) for x in keep) for w in r["left"][1])
    assert not any(w.sync for w in r["right"][1] + r["left"][1])


def test_two_cuts_one_each_side_front_to_back(cfg, route):
    r, info = route
    t = cfg.tasks.tube_cut
    k = [np.asarray(p, float) for p in t.cut.targets]
    x, rad = cfg.task.tube.ends[0][0], cfg.task.tube.radius
    start, far = geometry.tube_points(cfg)
    block = geometry.rope_block(cfg)
    assert k[0][0] < x - rad and k[2][0] > x + rad                        # one cut on each side
    for a, b in (k[:2], k[2:]):
        assert a[0] == b[0] and a[1] < b[1]                               # along the tube, front to back
        assert block.lo[1] < a[1] < block.lo[1] + 5 and b[1] > far[1]     # from the block's front, past the far end
        assert a[2] == b[2] < cfg.task.tube.z - rad                       # under the tube's bottom
    kn = r["right"][1][1:-1]
    assert all(w.step == 0.75 for w in kn)                                # 7.5 mm/s plan under the 10 mm/s cap (user 2026-12-24)
    assert all(w.straight for w in kn[1::2])                              # each cut a straight line


def test_the_tube_start_hangs_free_and_the_lifted_hold_leaves_room_for_the_cuts(cfg):
    """2026-12-29: the tube's start sticks out past the block's front (the gripper can lift it before any cut); with
    the gripper at its lifted hold both cuts keep the tools' limit (real chains)."""
    t = cfg.tasks.tube_cut
    start, far = geometry.tube_points(cfg)
    block = geometry.rope_block(cfg)
    assert start[1] < block.lo[1] - 20 and far[1] < block.hi[1]           # >= 20 mm of free end
    assert start[1] < t.grasp.point[1] < block.lo[1]                      # gripped on the free end
    up = np.asarray(t.grasp.point, float) + [0.0, 0.0, t.grasp.lift_hold]
    k = [np.asarray(p, float) for p in t.cut.targets]
    for c in range(len(k) // 2):
        a, b = k[2 * c], k[2 * c + 1]
        for y in np.arange(a[1], b[1] + 0.1, 1.0):
            assert tools.gap(cfg, [a[0], y, a[2]], up) >= tools.threshold(cfg)


def test_gripper_ends_pulling_the_tube_up(cfg, route):
    r, info = route
    g = cfg.tasks.tube_cut.grasp
    grip = r["left"][1]
    assert np.allclose(grip[-1].p, np.round(g.lift_to)) and np.allclose(grip[-2].p, np.round(g.lift_to))
    assert g.lift_to[2] > g.point[2] + 50 and g.lift_to[1] > g.point[1]   # higher and back along the tube
    assert not [w for w in grip if w.p[0] > g.point[0] + 30]              # no corners


def test_tube_animation_the_free_end_hangs_from_the_gripper(cfg):
    t = cfg.tasks.tube_cut
    a = TubeAnimation(cfg, t)
    start, far = geometry.tube_points(cfg)
    k = [np.asarray(p, float) for p in t.cut.targets]
    S = np.asarray(t.grasp.point, float)
    up = S + [0.0, 0.0, t.grasp.lift_hold]
    assert np.allclose(a.update(S, [0, 0, 200], True), [start, far])       # held down: flat
    pts = a.update(up, [0, 0, 200], True)                                  # lifted before any cut: the free end
    assert np.linalg.norm(pts[-2] - up) < 1e-6 and np.allclose(pts[0], far)
    edge = start + a.edge * a.e
    assert np.min(np.linalg.norm(pts - edge, axis=1)) < 1.0               # hangs down to the block's front
    for y in np.arange(k[0][1], k[1][1] + 1, 2.0):
        a.update(up, [k[0][0], y, k[0][2]], True)
    assert a.free_to() == a.edge                                           # one cut only: no more free
    for y in np.arange(k[2][1], 120.0, 2.0):
        a.update(up, [k[2][0], y, k[2][2]], True)
    assert a.free_to() > a.edge + 30                                       # both passed: free on to there

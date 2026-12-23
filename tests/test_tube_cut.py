"""Task setup tube_cut (task_setups/tube_cut, user 2026-12-21/22): a tube lying front to back on a silicone block's top;
the knife cuts along both sides of it only while the gripper holds it down (at its backup point while the knife cuts
near the start, then at the start), then the gripper pulls it up. Where the knife stops while the gripper moves is the
planner's (SCOTS), not a target point."""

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
    assert np.all(block.lo[:2] < start[:2]) and np.all(far[:2] < block.hi[:2])
    assert cfg.task.tube.radius == 4.0                                    # 8 mm: half of it sticks out
    names = {b.name for b in geometry.build_world(cfg, "right").keepouts}
    assert "silicone block" not in names and not any("tube" in n for n in names)   # cut material, not keep-outs


def _cut_points(cfg):
    return [np.round(np.asarray(p, float)) for p in cfg.tasks.tube_cut.cut.targets]


def test_the_knife_never_cuts_without_the_gripper_holding_the_tube(cfg, route):
    r, info = route
    g = cfg.tasks.tube_cut.grasp
    S, B = np.round(g.point), np.round(g.backup)
    kn, grip = r["right"][1], r["left"][1]
    # each cut's end is a supported stroke: the planner moves the knife along a cut only while the gripper holds
    # (coop.TargetPoint stroke / hold); to a cut's start it may go any time
    assert [w.stroke for w in kn] == [None, 0, None, 1] and all(w.contact for w in kn[1::2])
    holds = [w for w in grip if w.hold is not None]
    assert [(w.hold, tuple(w.p)) for w in holds] == [(0, tuple(B)), (0, tuple(S)), (1, tuple(B)), (1, tuple(S))]
    assert all(w.jaw == 0.0 and w.dwell > 0 for w in holds)              # jaws closed on the tube
    # the backup hold lets go once the start is clear of the rest of the cut; the start hold once the cut is done
    assert [w.leave[0] for w in holds] == ["rest", "done", "rest", "done"]
    assert np.allclose(holds[0].leave[2], S) and np.allclose(holds[1].leave[2], B)
    assert np.allclose(holds[3].leave[2], np.round(g.lift_to))


def test_only_target_points(cfg, route):
    """2026-12-22 (user): the knife has only each cut's start and end; the gripper the backup point, the tube's start
    and target 2 (with the jaws' actions there). No corners (grasp.hop.corners false): its way around the knife is
    the planner's."""
    r, info = route
    t = cfg.tasks.tube_cut
    for key in ("handover", "park", "in_mm", "over_z"):
        assert key not in t.cut
    assert [w.p.tolist() for w in r["right"][1]] == [p.tolist() for p in _cut_points(cfg)]
    assert np.allclose(r["right"][1][-1].p, np.round(t.goal_right))
    g = t.grasp
    keep = [np.round(g.point), np.round(g.backup), np.round(g.lift_to)]
    assert g.hop.corners is False
    assert all(any(np.allclose(w.p, x) for x in keep) for w in r["left"][1])
    # the knife waits at a cut's end (not the last) until the gripper has let go of the start
    tags = [w.mark for w in r["left"][1] if w.mark]
    assert [w.after for w in r["right"][1] if w.after] == tags == ["off_start_0"]
    assert not any(w.sync for w in r["right"][1] + r["left"][1])


def test_two_cuts_one_each_side_front_to_back(cfg, route):
    r, info = route
    t = cfg.tasks.tube_cut
    k = [np.asarray(p, float) for p in t.cut.targets]
    x, rad = cfg.task.tube.ends[0][0], cfg.task.tube.radius
    start, far = geometry.tube_points(cfg)
    assert k[0][0] < x - rad and k[2][0] > x + rad                        # one cut on each side
    for a, b in (k[:2], k[2:]):
        assert a[0] == b[0] and a[1] < start[1] and b[1] > far[1]         # along the tube, past both its ends
        assert a[2] == b[2] < cfg.task.tube.z - rad                       # under the tube's bottom
    kn = r["right"][1]
    assert all(w.step == 0.75 for w in kn)                                # 7.5 mm/s plan under the 10 mm/s cap (user 2026-12-24)
    assert all(w.straight for w in kn[1::2])                              # each cut a straight line


def test_the_holds_leave_room_for_the_cuts(cfg):
    """The knife cuts near the start with the gripper at the backup point, and from somewhere along the cut (where
    SCOTS stops it) on with the gripper at the start: both must be possible with the runtime tip-gap monitor's
    threshold at 30 mm/s (the gap the planner asks for there)."""
    from nova2scots import monitors as mon
    t = cfg.tasks.tube_cut
    S, B = np.asarray(t.grasp.point, float), np.asarray(t.grasp.backup, float)
    k = [np.asarray(p, float) for p in t.cut.targets]
    need = tools.threshold(cfg) + mon.prediction_margin(cfg) + mon.braking(30.0, cfg)
    for c in range(len(k) // 2):
        a, b = k[2 * c], k[2 * c + 1]
        line = [a + (y - a[1]) / (b[1] - a[1]) * (b - a) for y in np.arange(a[1], b[1] + 0.1, 1.0)]
        assert tools.gap(cfg, a, B) >= need                               # the cut's start, gripper at the backup
        ok = [i for i in range(len(line)) if min(tools.gap(cfg, p, S) for p in line[i:]) >= need]
        assert ok and min(tools.gap(cfg, p, B) for p in line[: ok[0] + 1]) >= need   # a point where both hold


def test_gripper_first_holds_at_the_backup_and_ends_pulling_the_tube_up(cfg, route):
    r, info = route
    g = cfg.tasks.tube_cut.grasp
    grip = r["left"][1]
    first = next(w for w in grip if w.jaw == 0.0)
    assert np.allclose(first.p, np.round(g.backup))                       # no grip at the start before the knife cuts
    assert np.allclose(grip[-1].p, np.round(g.lift_to)) and np.allclose(grip[-2].p, np.round(g.lift_to))
    assert np.allclose(grip[-3].p, np.round(g.point))                     # pulled up from the start, held there
    assert g.lift_to[2] > g.point[2] + 50 and g.lift_to[1] > g.point[1]   # higher and back along the tube
    assert not [w for w in grip if w.p[0] > g.point[0] + 30]              # no corners: the way around is SCOTS's


def test_tube_animation_lifts_the_tube_only_once_both_cuts_passed(cfg):
    t = cfg.tasks.tube_cut
    a = TubeAnimation(cfg, t)
    start, far = geometry.tube_points(cfg)
    k = [np.asarray(p, float) for p in t.cut.targets]
    up = np.asarray(t.grasp.lift_to, float)
    flat = a.update(up, k[0], True)
    assert np.allclose(flat, [start, far])                                # nothing cut: flat, though lifted
    for y in np.arange(k[0][1], k[1][1] + 1, 2.0):
        a.update(np.asarray(t.grasp.point, float), [k[0][0], y, k[0][2]], True)
    assert np.allclose(a.update(up, [0, 0, 200], True), [start, far])     # one cut only: still flat
    for y in np.arange(k[2][1], k[3][1] + 1, 2.0):
        a.update(np.asarray(t.grasp.point, float), [k[2][0], y, k[2][2]], True)
    pts = a.update(up, [0, 0, 200], True)
    assert np.allclose(pts[0], far)                                       # the far end rests on the block
    assert np.linalg.norm(pts[-2] - up) < 1e-6                            # held at the gripper's tip
    assert np.allclose(a.update(np.asarray(t.grasp.point, float), [0, 0, 200], True), [start, far])  # held down: flat

"""Task setup wax_layers (task_setups/wax_layers): the wax on its solid stand, the knife's held flat blade under the
remote centre of motion, the knife and nozzle routes (layer by layer, top first, each layer in strips) and the video's
wax animation. The task (params_wax_layers.yaml, layers.sweep "trail"): an 80 mm wax, the knife drawing its blade
across it toward +y, the nozzle following behind the blade. The earlier 44 mm design (params_wax_layers_small.yaml:
slices along x; the nozzle cleans one strip while the knife cuts the next, sweep "across" / "along")."""

import copy

import numpy as np
import pytest

from nova2scots import config, geometry, routes, tools
from nova2scots.arm import Arm
from nova2scots.wax_anim import WaxAnimation

SETUP = "task_setups/wax_layers/params_wax_layers.yaml"
SMALL = "task_setups/wax_layers/params_wax_layers_small.yaml"


@pytest.fixture(scope="module")
def cfg():
    return config.for_task(config.load_setup(SETUP), "wax_layers")


@pytest.fixture(scope="module")
def route(cfg):
    task = cfg.tasks.wax_layers
    start = {a: np.asarray(task[f"start_{a}"], float) for a in ("right", "left")}
    return routes.wax_layers_routes(cfg, task, start)


@pytest.fixture(scope="module")
def knife(cfg):
    return Arm(cfg, "right")


@pytest.fixture(scope="module")
def cfg_small():
    return config.for_task(config.load_setup(SMALL), "wax_layers")


@pytest.fixture(scope="module")
def route_small(cfg_small):
    task = cfg_small.tasks.wax_layers
    start = {a: np.asarray(task[f"start_{a}"], float) for a in ("right", "left")}
    return routes.wax_layers_routes(cfg_small, task, start)


@pytest.fixture(scope="module")
def knife_small(cfg_small):
    return Arm(cfg_small, "right")


def test_setup(cfg):
    assert cfg.rcm.enabled and cfg.rcm.lateral_max == 5.0                 # from the rcm setup (include)
    assert cfg.arms.left.instrument == "suction"
    assert cfg.tasks.wax_layers.coop.route == "wax_layers"
    assert cfg.rcm.arms.right.blade.x4 == [0.0, 0.0, 1.0]                  # the knife's blade held flat


def test_removed_layers_top_first_and_the_rest_stays(cfg):
    lay = geometry.wax_layers(cfg)
    w = cfg.task.wax
    assert len(lay) == w.layers == 3
    assert lay[0][1] == w.z[1]                                            # top first
    for (z0, z1), (n0, n1) in zip(lay, lay[1:]):
        assert z1 - z0 == w.layer and n1 == z0                            # stacked, no gaps
    assert geometry.wax_base(cfg) == (w.z[0], lay[-1][0])                 # the rest stays on the stand


def test_too_many_layers_refused(cfg):
    w = cfg.task.wax
    n = int((w.z[1] - w.z[0]) / w.layer) + 1                              # one layer more than the wax is tall
    c = config._wrap(config.merge(config.load_setup(SETUP), {"task": {"wax": {"layers": n}}}))
    with pytest.raises(ValueError):
        geometry.wax_layers(c)


def test_no_wax_no_layers():
    c = config.load()
    assert geometry.wax_layers(c) == [] and geometry.wax_base(c) is None and geometry.wax_stand(c) is None


def test_stand_is_a_keep_out_grown_less_upward(cfg):
    stand = geometry.wax_stand(cfg)
    assert stand.hi[2] == cfg.task.wax.z[0]                               # the wax stands on it
    for arm in ("right", "left"):
        d = geometry.derived(cfg, arm)
        b = next(b for b in geometry.build_world(cfg, arm).avoid if b.name == "wax stand")
        assert np.allclose(b.lo, stand.lo - [d.inflation, d.inflation, d.inflation_up])
        assert np.allclose(b.hi, stand.hi + [d.inflation, d.inflation, d.inflation_up])
        assert d.inflation_up == d.inflation_depth + d.obstacle < d.inflation


def test_schedule_lets_the_two_work_together():
    """While the knife cuts a strip the nozzle cleans the one cut before; a piece is cleaned after it is cut, and cut
    after the piece above it was cleaned (user 2026-12-19: the two tools work together)."""
    ph = routes.wax_schedule(3, 2)
    assert ph[0] == ((0, 0), None) and ph[-1] == (None, (2, 1)) and len(ph) == 7
    assert sum(1 for c, v in ph if c and v) == 5                          # both at work in 5 of the 7 phases
    cut_at = {c: i for i, (c, _) in enumerate(ph) if c}
    clean_at = {v: i for i, (_, v) in enumerate(ph) if v}
    assert sorted(cut_at) == sorted(clean_at) == [(i, k) for i in range(3) for k in range(2)]
    for (i, k), j in cut_at.items():
        assert clean_at[(i, k)] > j                                       # cleaned after it is cut
        if i:
            assert j > clean_at[(i - 1, k)]                               # cut after the piece above is clean
    one = routes.wax_schedule(3, 1)                                       # one strip: the two take turns
    assert all(not (c and v) for c, v in one) and len(one) == 6


def _order_runs(r, k, v):
    """Walk both routes on their one-sided orders only (mark / after): each arm passes its points in order, waiting at
    an `after` point until the other has passed its point marked with that tag. True when both get to the end."""
    i, seen = {k: 0, v: 0}, {k: set(), v: set()}
    other = {k: v, v: k}
    moved = True
    while moved:
        moved = False
        for a in (k, v):
            while i[a] < len(r[a][1]):
                w = r[a][1][i[a]]
                if w.after and w.after not in seen[other[a]]:
                    break
                if w.mark:
                    seen[a].add(w.mark)
                i[a], moved = i[a] + 1, True
    return all(i[a] == len(r[a][1]) for a in (k, v))


def test_one_sided_order_instead_of_barriers_small(cfg_small, route_small):
    """sweep across (user 2026-12-19: overlap more instead of waiting): no barriers; the nozzle cleans a piece once
    the knife_small is out of it, the knife_small starts a pass once the nozzle is ahead of it in the strip beside it."""
    r, info = route_small
    k, v = info["knife"], next(a for a in r if a != info["knife"])
    lay = cfg_small.tasks.wax_layers.layers
    assert lay.sweep == "across"
    assert not any(w.sync for a in (k, v) for w in r[a][1])
    phases = info["phases"]
    both = [j + 1 for j, (c, n) in enumerate(phases) if c and n]
    assert [w.after for w in r[k][1] if w.after] == [f"ahead_{j}" for j in both]
    assert [w.mark for w in r[k][1] if w.mark] == [f"out_{j + 1}" for j, (c, _) in enumerate(phases) if c]
    for w in (w for w in r[k][1] if w.mark):                              # "out": the knife_small lifted past the wax
        prev = r[k][1][r[k][1].index(w) - 1]
        assert prev.contact and w.p[0] == prev.p[0] and w.p[2] > prev.p[2]
    assert [w.after for w in r[v][1] if w.after] == [f"out_{j}" for j, (_, n) in enumerate(phases) if n]
    assert [w.mark for w in r[v][1] if w.mark] == [f"ahead_{j}" for j in both]
    x_in = cfg_small.task.wax.center_xy[0] - cfg_small.task.wax.radius - lay.out     # the knife_small's way in (its own side: -x)
    for w in (w for w in r[v][1] if w.mark):
        assert w.keep and w.p[0] - x_in >= lay.follow_mm - 0.5            # the nozzle that far ahead
    assert _order_runs(r, k, v)                                          # never waiting on each other
    wait = np.asarray(cfg_small.tasks.wax_layers.start_right, float) + [0, 0, lay.knife_wait_up]
    assert all(np.allclose(w.p, np.round(wait)) for w in r[k][1] if w.after)


def test_sweep_along_keeps_the_barriers_small(cfg_small):
    """layers.sweep "along" (rows along x): the phases end at barriers where each arm waits, as before."""
    c = config.for_task(config._wrap(config.merge(config.load_setup(SMALL), {"tasks": {"wax_layers": {
        "layers": {"sweep": "along"}}}})), "wax_layers")
    task = c.tasks.wax_layers
    start = {a: np.asarray(task[f"start_{a}"], float) for a in ("right", "left")}
    r, info = routes.wax_layers_routes(c, task, start)
    n = len(info["phases"])
    for a in r:
        tags = [(w.sync, w.p) for w in r[a][1] if w.sync]
        assert [t for t, _ in tags] == [f"phase_{j}" for j in range(1, n)]
        assert all(np.allclose(p, np.round(start[a])) for _, p in tags)   # back where it waits
        assert not any(w.mark or w.after for w in r[a][1])


def test_strips_split_the_wax_and_each_pass_cuts_one_small(cfg_small, route_small, knife_small):
    """Each pass: straight along x at the layer's lower face, from outside the wax to past it, with the blade (tip end
    at the target point, reaching back e mm along +y) over its whole strip."""
    r, info = route_small
    w = cfg_small.task.wax
    (cx, cy), R = w.center_xy, w.radius
    strips = geometry.wax_strips(cfg_small)
    assert len(strips) == w.passes == 2 and min(strips)[0] == cy - R and max(strips)[1] == cy + R
    e = knife_small.geo.e
    heel = [0.5 * (a + b) + 0.5 * e for a, b in strips]                   # the blade's base (+y end) on each pass
    assert abs(heel[0] - (cy + R)) < 3.0 and abs(heel[1] - cy) < 3.0       # at the rim first, then at the centre
    assert all(abs((b - a) - 2 * R / w.passes) < 1e-9 for a, b in strips)
    e, half_w = knife_small.geo.e, 3.5                                          # blade length, half its width (along x)
    wps = r[info["knife"]][1]
    cuts = [wp for wp in wps if wp.contact]
    assert len(cuts) == len(info["layers"]) * len(strips)
    for (c_ph, _), c in zip([p for p in info["phases"] if p[0]], cuts):
        (z0, _), (a, b) = info["layers"][c_ph[0]], strips[c_ph[1]]
        prev = wps[wps.index(c) - 1]
        assert c.straight and prev.p[2] == c.p[2] == z0 and prev.p[1] == c.p[1]
        assert prev.p[0] + half_w < cx - R and c.p[0] - half_w > cx + R    # the whole blade from outside to past it
        assert c.p[1] < a and c.p[1] + e > b                               # the blade over its whole strip


def test_held_blade_kinematics_small(cfg_small, knife_small):
    """Over the slice: the tip where asked, the tip frame the held blade frame, the shaft through the port, the
    wrist inside its limits."""
    off = geometry.arm_offset(cfg_small, "right")
    P = knife_small.pivot
    lim = np.radians([cfg_small.instrument.wrist_limits_deg.roll / 2, cfg_small.instrument.wrist_limits_deg.pitch,
                      cfg_small.instrument.wrist_limits_deg.yaw])
    from nova2scots import instrument as ins
    from nova2scots.vendor import kinematics as kin
    q = None
    for x in np.arange(290.0, 346.0, 5.0):
        p = np.array([x, 97.3, 102.0]) + off
        q = knife_small.ik(p, knife_small.q_start if q is None else q)
        assert q is not None
        th = knife_small.wrist(q)
        R4 = knife_small.R_yaw @ (kin.flange_pose(q) @ ins.flange_to_tip("right", knife_small.geo, th))[:3, :3]
        assert np.linalg.norm(knife_small.tip(q) - p) < 0.01
        assert np.allclose(R4, P.blade_R, atol=1e-9)
        assert np.allclose(R4[:, 0], [0, 0, 1]) and np.allclose(R4[:, 2], [0, -1, 0])   # flat, pointing -y
        assert np.linalg.norm(P.lateral(q)) < 0.01
        assert np.all(np.abs(th) <= lim)


def test_held_blade_refuses_beyond_the_wrist_limits_small(knife_small):
    P = knife_small.pivot
    far = P.port + 150.0 * np.array([0.0, 1.0, 0.0])                     # the blade would point back at the shaft
    assert P.straight_tip(far) is None and knife_small.ik(far, knife_small.q_start) is None


def test_tool_gap_uses_the_held_blade_small(cfg_small, knife_small):
    off, _ = tools.bodies(cfg_small)
    k = off["right"]                                                     # [housing end, wrist, yaw joint, tip] - tip
    assert np.allclose(k[3], 0.0)
    assert np.allclose(k[2], -knife_small.geo.e * knife_small.pivot.blade_R[:, 2])   # the blade: e back from the tip, along +y
    # the real gap (plan check, monitors) has the blade too: a point beside the blade's far end is near the knife_small
    tip = np.array([300.0, 97.3, 102.0])
    end = tip - knife_small.geo.e * knife_small.pivot.blade_R[:, 2]
    nozzle_tip = end - [0.0, 0.0, 10.0]                                  # 10 mm under the blade's far end
    straight = np.linalg.norm(np.cross(nozzle_tip - tip, np.asarray(cfg_small.rcm.arms.right.port) - tip)) / \
        np.linalg.norm(np.asarray(cfg_small.rcm.arms.right.port) - tip)        # to the old tip-port line
    assert tools.gap(cfg_small, tip, nozzle_tip) < 10.0 < straight


def test_nozzle_sweeps_each_strip_inside_the_rim_small(cfg_small, route_small):
    """sweep across: short columns across the strip (along y), from the knife_small's side of the wax to the nozzle's own,
    over the wax and inside the strip, none skipped after making way."""
    r, info = route_small
    v = next(a for a in r if a != info["knife"])
    w, lay = cfg_small.task.wax, cfg_small.tasks.wax_layers.layers
    (cx, cy), R = w.center_xy, w.radius
    strips = geometry.wax_strips(cfg_small)
    wps = r[v][1]
    spacing = (strips[0][1] - strips[0][0] - 2 * lay.row_inset) / (lay.rows_per_strip - 1)
    for i, (z0, z1) in enumerate(info["layers"]):
        zc = z1 + lay.above_face
        for k, (a, b) in enumerate(strips):
            pts = [wp.p for wp in wps if abs(wp.p[2] - zc) < 1e-9 and a - 1 <= wp.p[1] <= b + 1]
            xs = sorted({float(p[0]) for p in pts})
            assert len(xs) >= 6 and np.all(np.diff(xs) <= spacing + 1.0)   # columns as close as the rows were
            assert [float(p[0]) for p in pts] == sorted(float(p[0]) for p in pts)   # the knife_small's side (-x) first
            assert xs[0] < cx - R / 2 and xs[-1] > cx + R / 2
            assert all(np.hypot(p[0] - cx, p[1] - cy) < R for p in pts)    # over the wax
            assert all(a + lay.row_inset - 0.5 <= p[1] <= b - lay.row_inset + 0.5 for p in pts)
            assert all(wp.keep for wp in wps if abs(wp.p[2] - zc) < 1e-9)  # never skipped after making way


def _slice(anim, z, y, x0, x1, nozzle):
    for x in np.arange(x0, x1, 1.0):
        rgba = anim.update([x, y, z], nozzle)
    return rgba


def test_animation_one_piece_per_pass_then_cleaned_small(cfg_small):
    anim = WaxAnimation.for_config(cfg_small, "wax_layers")
    assert anim is not None and WaxAnimation.for_config(cfg_small, "no_such_task") is None
    assert anim.geoms == [f"wax_layer{i}_{k}" for i in range(3) for k in range(2)]
    (cx, cy), R = cfg_small.task.wax.center_xy, cfg_small.task.wax.radius
    far = [100.0, 100.0, 200.0]
    rgba = anim.update(far, far)
    assert not any(anim.cut) and all(c[3] == 1.0 for c in rgba)
    z0 = anim.layers[0][0]
    _slice(anim, z0, anim.ty[0], cx - R - 6, cx + R + 6, far)
    assert anim.cut == [True] + [False] * 5                                # one piece per pass
    _slice(anim, z0, anim.ty[0], cx + R + 6, cx + R + 8, far)              # still there: not again
    assert anim.n_cut == 1
    zc = anim.z_sweep[0]
    a, b = anim.strips[0]
    xs = np.linspace(cx - 0.5 * R, cx + 0.5 * R, 20)
    for k in range(10):                                                    # the nozzle sweeps strip 0
        for x in (xs if k % 2 == 0 else xs[::-1]):
            rgba = anim.update(far, [x, 0.5 * (a + b), zc])
        if anim.swept[0] >= 0.5 * anim.sweep_len[0]:
            break
    assert 0.0 < rgba[0][3] < 1.0 and rgba[1][3] == 1.0                    # partly swept: fading
    rgba = anim.update(far, [cx, cy, zc + 20.0])                           # lifted away: gone
    assert rgba[0][3] == 0.0 and anim.n_clean == 1
    anim.update([cx - R - 6, anim.ty[1], z0 + 6.0], far)                   # (the knife_small lifted out in between)
    _slice(anim, z0, anim.ty[1], cx - R - 6, cx + R + 6, far)
    assert anim.cut[:2] == [True, True]


def test_animation_cuts_in_order_small(cfg_small):
    anim = WaxAnimation.for_config(cfg_small, "wax_layers")
    (cx, cy), R = cfg_small.task.wax.center_xy, cfg_small.task.wax.radius
    anim.update([cx + R + 3, anim.ty[1], anim.layers[0][0]], [0, 0, 200])  # the 2nd strip before the 1st
    anim.update([cx + R + 3, anim.ty[0], anim.layers[1][0]], [0, 0, 200])  # the 2nd layer before the 1st
    assert not any(anim.cut)


# ---- the task: layers.sweep "trail" (user 2026-12-19: suction at the same time as the cut, the nozzle following the
# blade; the wax made wider and the stand and ports moved for it)

def _pieces(info):
    return [tuple(c) for c, _ in info["phases"]]


def test_trail_strips_along_the_blade_heel_at_the_rim_first(cfg, knife):
    """Strips along x (the blade's axis), the -x one first: the blade's heel (its -x end) at the wax's rim on the first
    pass of a layer, then further in (user 2026-12-19)."""
    w = cfg.task.wax
    (cx, cy), R = w.center_xy, w.radius
    assert cfg.tasks.wax_layers.layers.sweep == "trail" and 2 * R >= 80.0
    assert geometry.wax_strip_axis(cfg) == 0
    strips = geometry.wax_strips(cfg)
    assert len(strips) == w.passes == 4 and strips[0][0] == cx - R and max(strips)[1] == cx + R
    assert [a for a, _ in strips] == sorted(a for a, _ in strips)         # from -x on
    e = knife.geo.e
    heel = [0.5 * (a + b) - 0.5 * e for a, b in strips]                   # the tip at +x, the heel e back
    assert abs(heel[0] - (cx - R)) < 4.0 and all(np.diff(heel) > 0)
    assert all(0.5 * (a + b) - 0.5 * e < a and 0.5 * (a + b) + 0.5 * e > b for a, b in strips)   # blade over the strip


def _check_passes(cfg, r, info, knife, back):
    (cx, cy), R = cfg.task.wax.center_xy, cfg.task.wax.radius
    e, half_w = knife.geo.e, 3.5
    lay = cfg.tasks.wax_layers.layers
    assert lay.trail_rule and lay.wax_solid and "behind_mm" not in lay
    wps = r[info["knife"]][1]
    pieces = _pieces(info)
    assert pieces == [(i, k) for i in range(3) for k in range(4)]
    assert not any(w.sync for w in wps) and not any(w.dwell for w in wps)
    for j, (i, k) in enumerate(pieces):
        z0 = info["layers"][i][0]
        a, b = info["strips"][k]
        n = next(m for m, w in enumerate(wps) if w.piece == j)
        down, end = wps[n:n + 2]
        assert down.piece == end.piece == j                                 # only the slice's start and end
        assert down.p[2] == end.p[2] == z0 and end.contact and end.straight and not down.contact
        assert down.p[0] == end.p[0] and down.p[1] + half_w < cy - R and end.p[1] - half_w > cy + R
        assert end.p[0] > b and end.p[0] - e < a                             # the blade over its whole strip
        assert not end.after                                                  # never waits in a pass
        if back == "planner":
            # no way-back points: its next slice's start straight after this slice's end (or the end point)
            nxt = wps[n + 2]
            if j + 1 < len(pieces):
                assert nxt.piece == j + 1
                assert nxt.after == f"clean_{j}"                             # once this one is clean
            assert down.after == (f"clean_{j - 1}" if j else None)           # (no waiting spot: SCOTS and the
            continue                                                         # right of way, elect_on_conflict)
        far = wps[n + 2]                                                     # off the far side, its own side
        assert far.piece is None and far.p[0] == round(cx + lay.back_s) and far.p[2] == lay.back_z and far.p[1] > cy + R
        if j + 1 < len(pieces):
            assert far.after == f"clean_{j}"                                 # its next piece once this one is clean
            assert wps[n + 3].p[0] == far.p[0] and wps[n + 3].p[1] < cy - R  # back around the -x rim
            assert wps[n + 4].piece == j + 1
        assert not down.after


def test_trail_each_pass_draws_the_blade_across_the_wax(cfg, route, knife):
    """Each pass (layers.trail_rule, 2026-12-22: no waiting points; layers.wax_solid: the uncut wax is solid for the
    planner, so only the slice's own points): the slice's start outside the wax's front edge and its end past the far
    rim, straight along +y (the blade's edge) at the layer's lower face, the blade (tip at +x, e long) over its whole
    strip. The way down in front of the wax and up past it is the planner's, and (layers.knife_back "planner",
    2026-12-23: no way-back points) so is its way back to the next strip's front: it starts its next slice once the
    last piece is clean (after "clean_j" on that slice's start). No waiting spot: where the two meet, SCOTS and the
    right of way (closest to its goal first, also on a predicted conflict: coop.elect_on_conflict). No sync with the
    nozzle."""
    assert cfg.tasks.wax_layers.layers.knife_back == "planner"
    assert cfg.tasks.wax_layers.coop.elect_on_conflict
    _check_passes(cfg, *route, knife, "planner")


def test_trail_knife_back_around_has_the_way_back_points(cfg, knife):
    """layers.knife_back "around" (the earlier way, still available): after each slice off the far side to its own
    (-x) side and back around the -x rim to the next strip, its next piece once this one is clean (after "clean_j",
    on its own point off the far side)."""
    c = copy.deepcopy(cfg)
    c.tasks.wax_layers.layers["knife_back"] = "around"
    task = c.tasks.wax_layers
    start = {a: np.asarray(task[f"start_{a}"], float) for a in ("right", "left")}
    r, info = routes.wax_layers_routes(c, task, start)
    _check_passes(c, r, info, knife, "around")


def test_trail_knife_back_over_parks_until_the_nozzle_is_clear(cfg):
    """Without trail_rule and behind_mm, layers.knife_back "over" (the earlier way): back over the wax, parked behind
    it until the nozzle is clear."""
    import copy
    c = copy.deepcopy(cfg)
    c.tasks.wax_layers.layers["knife_back"] = "over"
    c.tasks.wax_layers.layers["trail_rule"] = False
    c.tasks.wax_layers.layers["behind_mm"] = None
    task = c.tasks.wax_layers
    start = {a: np.asarray(task[f"start_{a}"], float) for a in ("right", "left")}
    r, info = routes.wax_layers_routes(c, task, start)
    (cx, cy), R = c.task.wax.center_xy, c.task.wax.radius
    wps = r[info["knife"]][1]
    for j in range(len(_pieces(info))):
        n = wps.index(next(w for w in wps if w.mark == f"in_{j}"))
        assert wps[n + 3].after == f"clean_{j}" and wps[n + 3].p[1] > cy + R  # parked behind the wax until the
        assert not any(w.after for w in wps[n - 2:n + 3])                     # nozzle is out of its way


def test_trail_nozzle_sweeps_each_strip_behind_the_blade(cfg, route):
    """layers.trail_rule: the nozzle's only points are each strip's sweep start and end (2026-12-22, user: no over
    and up points): from the start straight along +y over the strip at the blade's speed (30 mm/s) to the end (mark
    clean_j). How it gets from one sweep's end to the next one's start is the planner's. No waiting point and no
    sync: both points carry the trailing rule (TargetPoint.trail: never ahead of the blade along +y; before the
    blade is in, behind its start, where the planner holds it)."""
    r, info = route
    k, v = info["knife"], next(a for a in r if a != info["knife"])
    w, lay = cfg.task.wax, cfg.tasks.wax_layers.layers
    (cx, cy), R = w.center_xy, w.radius
    kw, vw = r[k][1], r[v][1]
    assert not any(x.sync or x.after or x.dwell for x in vw)
    assert len(vw) == 2 * len(_pieces(info)) + 1                          # the sweeps, then back to its start
    for j, (i, s) in enumerate(_pieces(info)):
        zc = info["layers"][i][1] + lay.above_face
        sweep = vw[2 * j:2 * j + 2]
        down_k = [x for x in kw if x.piece == j and not x.contact][-1]      # the knife's start of the slice
        for x in sweep:
            t, jj, u_entry = x.trail
            assert np.allclose(t, [0, 1, 0]) and jj == j and abs(u_entry - down_k.p[1]) < 1.0
        assert sweep[0].mark is None and sweep[1].mark == f"clean_{j}"
        assert all(abs(x.p[2] - zc) < 1e-9 and x.keep for x in sweep) and sweep[1].straight
        a, b = info["strips"][s]
        assert all(a < x.p[0] < b for x in sweep)
        assert sweep[0].p[1] < sweep[1].p[1] and all(np.hypot(x.p[0] - cx, x.p[1] - cy) <= R - lay.edge_in + 1e-6
                                                     for x in sweep)
        assert sweep[1].step == lay.sweep_step == lay.cut_step               # the blade's speed
    assert _order_runs(r, k, v)


def test_trail_held_blade_kinematics(cfg, knife):
    """Over a slice: the tip where asked, the tip frame the held blade frame (flat, pointing +x), the shaft through the
    port, the wrist inside its limits."""
    off = geometry.arm_offset(cfg, "right")
    P = knife.pivot
    lim = np.radians([cfg.instrument.wrist_limits_deg.roll / 2, cfg.instrument.wrist_limits_deg.pitch,
                      cfg.instrument.wrist_limits_deg.yaw])
    from nova2scots import instrument as ins
    from nova2scots.vendor import kinematics as kin
    (cx, cy), R = cfg.task.wax.center_xy, cfg.task.wax.radius
    for x in (cx - R + 10 + 13.3, cx + R - 10 + 13.3):                    # the first and last strip's pass lines
        q = None
        for y in np.arange(cy - R - 6, cy + R + 6.1, 5.0):
            p = np.array([x, y, 102.0]) + off
            q = knife.ik(p, (P.seed_near(p) if q is None else q))
            assert q is not None
            th = knife.wrist(q)
            R4 = knife.R_yaw @ (kin.flange_pose(q) @ ins.flange_to_tip("right", knife.geo, th))[:3, :3]
            assert np.linalg.norm(knife.tip(q) - p) < 0.01
            assert np.allclose(R4[:, 0], [0, 0, 1], atol=1e-9) and np.allclose(R4[:, 2], [1, 0, 0], atol=1e-9)
            assert np.linalg.norm(P.lateral(q)) < 0.01
            assert np.all(np.abs(th) <= lim)


def test_trail_animation_cut_along_y_and_swept_while_cut(cfg):
    anim = WaxAnimation.for_config(cfg, "wax_layers")
    assert anim.geoms == [f"wax_layer{i}_{k}" for i in range(3) for k in range(4)]
    (cx, cy), R = cfg.task.wax.center_xy, cfg.task.wax.radius
    far = [100.0, 100.0, 200.0]
    z0, zc = anim.layers[0][0], anim.z_sweep[0]
    a, b = anim.strips[0]
    x_n = 0.5 * (a + b)
    for y in np.arange(cy - R - 6, cy + R - 20, 1.0):                     # the knife half way, the nozzle behind it
        rgba = anim.update([anim.ty[0], y, z0], [x_n, y - 40.0, zc])
    assert not anim.cut[0] and anim.swept[0] > 0.0 and 0.0 < rgba[0][3] < 1.0     # swept while it is being cut
    for y in np.arange(cy + R - 20, cy + R + 6, 1.0):
        anim.update([anim.ty[0], y, z0], [x_n, y - 40.0, zc])
    assert anim.cut == [True] + [False] * 11                              # cut once past the far rim
    anim.update([anim.ty[1], cy + R + 3, z0], far)                         # the next strip: not on its pass line
    assert anim.n_cut == 1

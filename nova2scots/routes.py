"""
Per-arm routes for the collaborative planner (nova2scots/coop.py), built from each task's own section in
config/params.yaml (the same points as the earlier scripted versions: swap start / goal, side_cut passes and grip
points, probe points). Only the TASK's order is fixed here (sync tags: the gripper holds the sponge before the knife
slices, the knife is out before the gripper lets go, the gripper assists while the knife probes); who moves first,
who waits and who makes way for whom is left to the joint game (coop.py), as in the Franka project.

    routes, info = build_routes(cfg, task, controllers)     # {arm: (start, [TargetPoint], jaw0)}, report info

Speeds: TRANSFER = 3 mm per 0.1 s step per axis (30 mm/s; the safety controllers' speed zones still cap it), SPONGE =
3 mm per step (30 mm/s, user 2026-11-30; was 1 = 10 mm/s) for every move near or in the sponge; a route may set its
own slower step (the rope and wax cuts: 1 = 10 mm/s). Contact = the arm presses or
cuts the sponge on that segment and while waiting at its end: it never makes way there.
"""

import numpy as np

from .coop import TargetPoint as W

ARMS = ("right", "left")
TRANSFER, SPONGE = 0.75, 0.75       # mm per 0.1 s step = 7.5 mm/s per axis (user 2026-12-24: plan under the 10 mm/s cap; 2026-12-23: 1.0; was 3.0 = 30), in the air AND in the sponge (user 2026-11-30;
                                    # was 2.0, 1.0 = 20 and 10 mm/s). The safety controllers' speed zones are 30 too
CLOSE = 10                      # steps (1 s) to close / open the jaws


def build_routes(cfg, task, controllers):
    kind = task.get("coop", {}).get("route", "goal")
    start = {a: np.round(np.asarray(task[f"start_{a}"], float)) for a in ARMS}
    if kind == "goal":
        return {a: (start[a], [W(task[f"goal_{a}"], TRANSFER)], 0.0) for a in ARMS}, {"route": "goal"}
    if kind == "side_cut":
        return side_cut_routes(cfg, task, start)
    if kind == "probe":
        return probe_routes(cfg, task, start, controllers)
    if kind == "grasp":
        return grasp_routes(cfg, task, start)
    if kind == "rope_cut":
        return rope_cut_routes(cfg, task, start)
    if kind == "wax_layers":
        return wax_layers_routes(cfg, task, start)
    if kind == "tube_cut":
        return tube_cut_routes(cfg, task, start)
    if kind == "excision":
        return excision_routes(cfg, task, start)
    if kind == "scoring":
        return scoring_routes(cfg, task, start)
    raise ValueError(f"unknown coop route {kind!r}")


def _slices(sc, passes, z, x0, last_sync=None):
    """Knife target points from (x0, y_out, z): each pass in to y_in and back out (strokes times), straight, in contact;
    between passes along y_out to the next x."""
    out = []
    for i, ps in enumerate(passes):
        x, y_in = float(ps["x"]), float(ps["y_in"])
        if i and x != x0:
            out.append(W([x, sc.y_out, z], SPONGE, straight=True))
        for _ in range(int(ps.get("strokes", 1))):
            out.append(W([x, y_in, z], SPONGE, straight=True, contact=True))
            out.append(W([x, sc.y_out, z], SPONGE, straight=True, contact=True))
        x0 = x
    out[-1].sync = last_sync
    return out


def _top_cuts(sc, passes, z, hz, last_sync=None):
    """side_cut.entry = top (T3, user 2026-11-27: the blade is vertical and cuts FROM THE TOP): each pass comes down
    into the sponge at (x, y_start), cuts to (x, y_in) and lifts straight out; between passes over the top at hover_z.
    The in-sponge parts are marked as lines only so that coop.blade turns them into the blade-plane rule (SCOTS plans
    the path; nothing is a fixed line)."""
    ys, out = float(sc.y_start), []
    for i, ps in enumerate(passes):
        x, y_in = float(ps["x"]), float(ps["y_in"])
        if i:
            out.append(W([x, ys, hz], TRANSFER))
        out += [W([x, ys, z], SPONGE, straight=True, contact=True), W([x, y_in, z], SPONGE, straight=True, contact=True)]
        if sc.get("return_cut", False):       # T12: back through the cut, and out where it came in
            out += [W([x, ys, z], SPONGE, straight=True, contact=True), W([x, ys, hz], SPONGE, straight=True)]
        else:
            out += [W([x, y_in, hz], SPONGE, straight=True)]
    out[-1].sync = last_sync
    return out


def _swap_xy(p):
    return [p[1], p[0], *list(p)[2:]]


def side_cut_routes(cfg, task, start):
    if task.side_cut.get("axis") == "x":
        # T12 (user 2026-12-12): a cut ALONG X (parallel to the line between the two arms). Same routes as a cut along
        # y, built with x and y exchanged and exchanged back: passes {y, x_in}, x_start / x_out, grip points as usual
        import copy
        t = copy.deepcopy(task)
        s2 = t.side_cut
        s2["axis"] = "y"
        s2["passes"] = [dict({k: v for k, v in dict(ps).items() if k not in ("y", "x_in")}, x=ps["y"], y_in=ps["x_in"])
                        for ps in task.side_cut.passes]
        for a, b in (("x_start", "y_start"), ("x_out", "y_out")):
            if task.side_cut.get(a) is not None:
                s2[b] = task.side_cut[a]
        for k in ("approach", "point", "press"):
            if s2["grip"].get(k) is not None:
                s2["grip"][k] = _swap_xy([float(v) for v in s2["grip"][k]])
        for k in ("peel", "home_via"):
            if s2["grip"].get(k) is not None:
                s2["grip"][k] = [_swap_xy([float(v) for v in w]) for w in s2["grip"][k]]
        routes, info = side_cut_routes(cfg, t, {a: np.asarray(_swap_xy(start[a]), float) for a in start})
        out = {}
        for a, (p0, wps, delay) in routes.items():
            for w in wps:
                w.p = np.asarray(_swap_xy(w.p), float)
            out[a] = (start[a], wps, delay)
        info["route"] += ", along x"
        return out, info
    sc, g = task.side_cut, task.side_cut.grip
    z, hz = float(sc.cut_z), float(sc.hover_z)
    passes = [dict(p) for p in sc.passes]
    x0 = float(passes[0]["x"])
    approach, grip_pt = np.asarray(g.approach, float), np.asarray(g.point, float)
    open_pct = float(g.open_pct)
    top = sc.get("entry") == "top"
    if top:                                                   # waits above the first pass until the gripper holds
        knife = [W([x0, float(sc.y_start), hz], TRANSFER, sync="held")]
    else:
        knife = [W([x0, sc.y_out, hz], TRANSFER), W([x0, sc.y_out, z], SPONGE, straight=True, sync="held")]
    info = {"route": f"side_cut ({g.when})"}
    if g.when == "support":
        # T10 (user 2026-11-27): NOTHING about the hand-off is scripted. The gripper presses at its preferred spot;
        # the knife cuts once it holds, back to front; when and whether the gripper lets go, where it presses again
        # and how it gets there is decided by the planner (coop.support, CoopPlanner.support_step)
        x, y_in = float(passes[0]["x"]), float(passes[0]["y_in"])
        knife += [W([x, y_in, z], SPONGE, straight=True, contact=True, sync="through")]
        lift_out = sc.get("exit") == "lift"
        back_cut = bool(sc.get("return_cut", False))
        if back_cut:
            # T11 (user 2026-12-01: "it did the cut one way, not the other way back: make it do the full cut"): the
            # knife cuts BACK through the sponge to where it came in behind it (sync "back"), supported like the way
            # in (coop.support: the gripper holds through both strokes and regrips on its own), then lifts out there
            knife += [W([x, sc.y_out, z], SPONGE, straight=True, contact=True, sync="back"),
                      W([x, sc.y_out, hz], SPONGE, straight=True)]
        elif lift_out:
            # T11 (user 2026-12-01: "only cut with gripper support", the draw-back through the cut ran unsupported):
            # the knife leaves the sponge STRAIGHT UP at the end of its cut while the gripper still presses (sync
            # "out"); only then does the gripper let go, and the knife goes home above the sponge
            knife += [W([x, y_in, float(sc.knife_exit_z)], SPONGE, straight=True, contact=True, sync="out")]
        else:
            knife += [W(w, SPONGE, straight=True, contact=True) for w in sc.get("knife_return", [])]
        knife += [W(start["right"], SPONGE, straight=True)]
        hold = W(grip_pt, contact=True, sync="through")
        hold.support = True
        grip = [W([*approach[:2], hz], TRANSFER, jaw=open_pct), W(approach, SPONGE, straight=True),
                W(grip_pt, SPONGE, straight=True, contact=True),
                W(grip_pt, jaw=0.0, dwell=CLOSE, contact=True, sync="held"), hold]
        if g.get("after_knife", False):
            # T12 (2026-12-12): the gripper waits at its start until the knife stands above its cut line, then comes
            # across. Both approaching at once closed at 36 mm/s with the tools 29 mm apart: the run-time spacing
            # monitor (its limit grows with the closing speed) held both arms for 0.5 s in the full-speed rehearsal
            knife[0].sync = "knife_above"
            grip.insert(0, W(start["left"], sync="knife_above"))
        if back_cut:
            hold_b = W(grip_pt, contact=True, sync="back")
            hold_b.support = True
            grip += [hold_b]
        grip += [W(grip_pt, contact=True, sync="out")] if (lift_out and not back_cut) else []
        grip += [W(approach, SPONGE, straight=True)]
        ex = g.get("expose")
        if ex:
            # T12 (user 2026-12-12: "at the end make the gripper go to the cut line, then open the gripper and press
            # down to expose the cut line"): once the knife is home (sync "knife_gone": no such tag on the knife, so it
            # waits until the knife is done) the gripper goes above the cut line, opens its jaws (they open ACROSS the
            # line: the task's gripper roll), presses them down either side of the cut, holds, lifts and closes
            pt = np.asarray(ex.point, float)
            above = [pt[0], pt[1], approach[2]]
            ejaw, hold_n = float(ex.get("open_pct", 100.0)), int(round(float(ex.get("hold_s", 2.0)) * 10))
            grip += [W(approach, sync="knife_gone"), W(above, TRANSFER), W(above, jaw=ejaw, dwell=CLOSE),
                     W(pt, float(ex.get("press_step", 1.0)), straight=True, contact=True),
                     W(pt, dwell=hold_n, contact=True), W(above, SPONGE, straight=True), W(above, jaw=0.0, dwell=CLOSE)]
            info["route"] += ", then the open jaws press on the cut line"
        grip += [W(start["left"], TRANSFER)]
        return {"right": (start["right"], knife, 0.0), "left": (start["left"], grip, 0.0)}, info
    if g.when == "hold":
        # the gripper comes in, closes and holds; the knife slices (pass by pass) once it holds; the gripper lets
        # go once the knife is out of the sponge
        knife += _slices(sc, passes, z, x0, last_sync=None)
        knife += [W([knife[-1].p[0], sc.y_out, hz], SPONGE, straight=True, sync="out"), W(start["right"], TRANSFER)]
        grip = [W([*approach[:2], hz], TRANSFER, jaw=open_pct), W(approach, SPONGE, straight=True),
                W(grip_pt, SPONGE, straight=True, contact=True),
                W(grip_pt, jaw=0.0, dwell=CLOSE, contact=True, sync="held"),
                W(grip_pt, contact=True, sync="out"),
                W(grip_pt, jaw=open_pct, dwell=CLOSE, contact=True),
                W([*approach[:2], grip_pt[2]], SPONGE, straight=True),
                W([*approach[:2], hz], SPONGE, straight=True), W(start["left"], TRANSFER, jaw=0.0)]
        return {"right": (start["right"], knife, 0.0), "left": (start["left"], grip, 0.0)}, info
    if g.when == "after":
        # the gripper presses the sponge (jaws closed) while the knife slices; once the knife is out it grips the
        # cut layer and peels it (grip.peel); the knife goes home meanwhile
        press = np.asarray(g.press, float)
        if top:
            knife += _top_cuts(sc, passes, z, hz, last_sync="sliced")
            knife += [W(start["right"], TRANSFER)]
        elif sc.get("one_way", False):
            # T13 (user 2026-12-12: "from back to front"): ONE stroke from behind the sponge through the front edge to
            # y_in in front of it; the knife lifts out there, in front of the sponge, and goes home over it
            x, y_in = float(passes[0]["x"]), float(passes[0]["y_in"])
            knife += [W([x, y_in, z], SPONGE, straight=True, contact=True, sync="sliced"),
                      W([x, y_in, hz], SPONGE, straight=True), W(start["right"], TRANSFER)]
        else:
            knife += _slices(sc, passes, z, x0, last_sync="sliced")
            knife += [W([knife[-1].p[0], sc.y_out, hz], SPONGE, straight=True), W(start["right"], TRANSFER)]
        grip = [W([*press[:2], hz], TRANSFER, jaw=0.0), W(press, SPONGE, straight=True, contact=True),
                W(press, contact=True, sync="held"), W(press, contact=True, sync="sliced"),
                W([*press[:2], hz], SPONGE, straight=True), W([*approach[:2], hz], TRANSFER, jaw=open_pct),
                W(approach, SPONGE, straight=True), W(grip_pt, SPONGE, straight=True, contact=True),
                W(grip_pt, jaw=0.0, dwell=CLOSE, contact=True)]
        grip += [W(w, SPONGE, straight=True, contact=True) for w in g.get("peel", [])]
        last = grip[-1].p
        if g.get("show_s"):                                   # T5 (user 2026-12-12): hold the lifted layer up to show it
            grip += [W(last, dwell=int(round(float(g.show_s) * 10)), contact=True)]
        grip += [W(last, jaw=open_pct, dwell=CLOSE), W([*approach[:2], last[2]], SPONGE, straight=True),
                 W([*approach[:2], hz], SPONGE, straight=True)]
        grip += [W(w, TRANSFER, jaw=0.0) for w in g.get("home_via", [])]      # T12: the way home over a proven corridor
        grip += [W(start["left"], TRANSFER, jaw=0.0)]
        return {"right": (start["right"], knife, 0.0), "left": (start["left"], grip, 0.0)}, info
    if g.when == "press" and top:
        # T12 (user 2026-12-12): the gripper presses the sponge (jaws closed) while the knife cuts from the top; once
        # the knife is out it lifts off and both go home (T3 without the peel)
        press = np.asarray(g.press, float)
        if sc.get("low_entry_z") is not None:
            # T12 crossed cut (2026-12-12): straight down beside the pressing gripper there is no room at mid-height, so
            # the knife comes down BEHIND the sponge (y_out), slides forward just above the top (low_entry_z) to
            # y_start, enters there and is pulled back out to y_in; it waits above y_out until the gripper holds
            x, ys, y_in, ze = float(passes[0]["x"]), float(sc.y_start), float(passes[0]["y_in"]), float(sc.low_entry_z)
            # (entry_y: it comes down further behind, where the tools are further apart, and slides forward SLOWLY: at
            # 40 mm/s the descent at y_out closed on the gripper at 16-24 mm/s and tripped the tool-spacing monitor)
            ey = float(sc.get("entry_y", sc.y_out))
            if sc.get("push"):
                # (push: the knife goes down to the cut height BEHIND the sponge (y_out), cuts forward through the back edge
                # to y_in, comes back out the same way and lifts behind the sponge; the gripper holds until it is out)
                knife = [W([x, ey, hz], TRANSFER, sync="held"), W([x, ey, ze], SPONGE, straight=True),
                         W([x, sc.y_out, ze], 1.0, straight=True), W([x, sc.y_out, z], 1.0, straight=True),
                         W([x, y_in, z], 1.0, straight=True, contact=True),      # (slow: it closes on the gripper's shaft)
                         W([x, sc.y_out, z], SPONGE, straight=True, contact=True, sync="sliced"),
                         W([x, sc.y_out, hz], SPONGE, straight=True)]
            else:
                knife = [W([x, ey, hz], TRANSFER, sync="held"), W([x, ey, ze], SPONGE, straight=True),
                         W([x, ys, ze], 1.0 if "entry_y" in sc else SPONGE, straight=True), W([x, ys, z], 1.0, straight=True, contact=True),
                         W([x, y_in, z], SPONGE, straight=True, contact=True, sync="sliced"),
                         W([x, y_in, hz], SPONGE, straight=True)]
        else:
            knife += _top_cuts(sc, passes, z, hz, last_sync="sliced")
        knife += [W(start["right"], TRANSFER)]
        grip = [W([*press[:2], hz], TRANSFER, jaw=0.0), W(press, float(g.get("press_step", SPONGE)), straight=True, contact=True),
                W(press, contact=True, sync="held"), W(press, contact=True, sync="sliced"),
                W([*press[:2], hz], SPONGE, straight=True)]
        ex = g.get("expose")
        if ex:                                   # T12: once the knife is home, the open jaws press on the cut line
            pt = np.asarray(ex.point, float)
            above = [pt[0], pt[1], float(ex.get("above_z", 97.0))]
            ejaw, hold_n = float(ex.get("open_pct", 100.0)), int(round(float(ex.get("hold_s", 2.0)) * 10))
            grip += [W([*press[:2], hz], sync="knife_gone"), W([pt[0], pt[1], hz], TRANSFER), W(above, SPONGE, straight=True),
                     W(above, jaw=ejaw, dwell=CLOSE), W(pt, float(ex.get("press_step", 1.0)), straight=True, contact=True),
                     W(pt, dwell=hold_n, contact=True), W(above, SPONGE, straight=True), W(above, jaw=0.0, dwell=CLOSE),
                     W([pt[0], pt[1], hz], SPONGE, straight=True)]
            info["route"] += ", then the open jaws press on the cut line"
        grip += [W(start["left"], TRANSFER, jaw=0.0)]
        if g.get("after_knife", False):          # the gripper comes across only once the knife stands above its line
            knife.insert(0, W(knife[0].p, TRANSFER, sync="knife_above"))
            grip.insert(0, W(start["left"], sync="knife_above"))
        return {"right": (start["right"], knife, 0.0), "left": (start["left"], grip, 0.0)}, info
    raise ValueError(f"side_cut grip.when {g.when!r} has no collaborative route")


def probe_routes(cfg, task, start, controllers):
    """T2 dry: per point the gripper reaches its assist position (certified hold) and stays while the knife goes
    straight down to the lowest certified height above the point and back up."""
    from .probe import assist_position, lowest_certified_z
    pr = task.probe
    floor = float(cfg.task.sponge.top_z) - float(cfg.task.sponge.d_max)
    knife, grip, pts = [], [], []
    top, stab = float(cfg.task.sponge.top_z), None
    if (task.get("coop") or {}).get("blade"):                 # the blade's tip axis in the world (held wrist, tool tilt)
        from .arm import Arm
        A = Arm(cfg, "right")
        stab = (A.R_yaw @ A.R_flange @ A.T_tcp()[:3, :3])[:, 2]
        if stab[2] > -0.3:
            raise RuntimeError(f"probe: the blade points too flat for a stab (tip axis {np.round(stab, 2).tolist()})")
    for i, (px, py) in enumerate([tuple(p) for p in pr.points[: int(pr.n_points)]]):
        assist = assist_position(cfg, controllers["left"], (px, py), pr)
        low = lowest_certified_z(cfg, controllers["right"], (px, py), pr.hover_z, floor)
        if assist is None or low is None:
            raise RuntimeError(f"probe: no assist position / certified descent for ({px:g}, {py:g})")
        if stab is not None:
            # coop.blade (user 2026-11-27: SCOTS plans the probe too): a STAB along the blade's own axis. The knife
            # comes down to the entry point 1 mm above the sponge, beside the target, from where the target lies
            # straight along the blade (so the whole way in and out is inside the blade plane), and back the same way
            entry = np.round(np.array([px, py, low]) - stab * ((top + 1.0 - low) / -stab[2]))
            above = [entry[0], entry[1], pr.hover_z]
            knife += [W(above, TRANSFER, sync=f"assist{i}"), W(entry, SPONGE, straight=True),
                      W([px, py, low], SPONGE, straight=True), W(entry, SPONGE, straight=True),
                      W(above, SPONGE, straight=True, sync=f"up{i}")]
        else:
            knife += [W([px, py, pr.hover_z], TRANSFER, sync=f"assist{i}"), W([px, py, low], SPONGE, straight=True),
                      W([px, py, pr.hover_z], SPONGE, straight=True, sync=f"up{i}")]
        grip += [W(assist, TRANSFER, sync=f"assist{i}"), W(assist, sync=f"up{i}")]
        pts.append({"point": [px, py], "lowest_z": float(low), "above_sponge_mm": float(low - cfg.task.sponge.top_z),
                    "assist": assist.tolist(), "assist_mm": float(np.linalg.norm(assist[:2] - (px, py)))})
    knife.append(W(start["right"], TRANSFER))
    grip.append(W(start["left"], TRANSFER))
    return {"right": (start["right"], knife, 0.0), "left": (start["left"], grip, 0.0)}, \
        {"route": "probe", "probe_points": pts}


def grasp_routes(cfg, task, start):
    """Task setup rope (task_setups/rope): one arm comes over a point with its jaws open, goes straight down onto it,
    closes its jaws and holds; the other arm stays where it is."""
    g = task.grasp
    arm = str(g.get("arm", "left"))
    point = np.asarray(g.point, float)
    above = [point[0], point[1], float(g.hover_z)]
    path = [W(above, TRANSFER, jaw=float(g.open_pct)), W(point, SPONGE, straight=True),
            W(point, jaw=0.0, dwell=CLOSE, contact=True),
            W(point, dwell=int(round(float(g.get("hold_s", 0.0)) * 10)), contact=True)]
    other = next(a for a in ARMS if a != arm)
    routes = {arm: (start[arm], path, 0.0), other: (start[other], [W(start[other], TRANSFER)], 0.0)}
    return routes, {"route": "grasp", "arm": arm, "point": point.tolist()}


def rope_cut_routes(cfg, task, start):
    """Task setup rope_cut (task_setups/rope_cut): two targets per arm.
    Gripper: target 1 = grasp.point, the top of the rope's gripper-side end (jaws open from its start, closed there); target 2 = grasp.lift_to, higher and toward the knife: it draws the rope up and back along
    the cut. Knife (cut.targets): target 1 where the rope enters the silicone on the gripper's side, at the cut height;
    target 2 along the rope at its other end.
    Only these target points (2026-12-22, user): no waiting point, no meeting; each goes to its target 1 and on to its
    target 2 at 30 mm/s. One order (2026-12-23, user): the gripper pulls (its target 2) only once the knife is at its
    target 1 (the cut starts): it holds the rope at its target 1 meanwhile. How each gets there and where it stands while the other is in its way is the planner's
    (SCOTS: the reach controllers and the relative controller); straight to target 1 only with cut.straight_in."""
    g, cut = task.grasp, task.cut
    arm = str(g.get("arm", "left"))
    knife = next(a for a in ARMS if a != arm)
    g1, g2 = np.asarray(g.point, float), np.asarray(g.lift_to, float)
    k1, k2 = (np.asarray(t, float) for t in cut.targets)
    hold_n = int(round(float(g.get("hold_s", 0.0)) * 10))
    step = float(cut.get("step", SPONGE))
    # 2026-12-22 (user): only the target points, and neither arm waits for the other: the knife sets off for its
    # target 1 while the gripper goes to grasp the rope; how each gets to its targets and where it stands is SCOTS's.
    # The gripper starts with its jaws open (it opens them at its start) and closes them at target 1
    # (2026-12-31, user: "1", joint limits) target points on the way to target 1, before the rope is held:
    # grasp.approach_via (the straight start -> target 1 line passes a near-singular band, where SCOTS certifies no move)
    via = [W(np.asarray(v, float), TRANSFER) for v in (g.get("approach_via") or [])]
    for w in via:                       # passed through, not stood at: arrived within one cell (grasp.approach_tol)
        w.pass_tol = float(g.get("approach_tol", 2.5))
    grip = via + [W(g1, TRANSFER, contact=True),                                    # target 1, the rope's top
            # (jaws closed there) and it pulls only once the knife has started the cut (user 2026-12-23: "the rope
            # begins pulling only after the knife reaches its first target"): the task's order, no point added
            W(g1, jaw=0.0, dwell=CLOSE, contact=True, after="cut_started"),
            W(g2, TRANSFER, straight=bool(g.get("lift_straight", False)), contact=True),   # target 2, rope
            # drawn out (not a straight line by default: the planner's moves are certified inputs, multiples of 10 mm/s
            # under a 30 mm/s 3D cap, and none keeps within 1 mm of a 66 up / 31 across line: the gripper ran out of moves)
            W(g2, dwell=hold_n, contact=True)]
    kn = [W(k1, step, straight=bool(cut.get("straight_in", False)), contact=True, mark="cut_started"),   # target 1
          W(k2, step, straight=bool(cut.get("straight", True)), contact=True)]      # target 2
    routes = {arm: (start[arm], grip, float(g.open_pct)), knife: (start[knife], kn, 0.0)}
    return routes, {"route": "rope_cut", "arm": arm, "gripper_targets": [g1.tolist(), g2.tolist()],
                    "knife_targets": [k1.tolist(), k2.tolist()]}


def wax_schedule(n_layers, n_strips):
    """Task setup wax_layers: the phases of the work, [(cut, clean)] with cut / clean a (layer, strip) or None. The knife
    cuts the pieces in order (layer by layer, strip by strip); the nozzle cleans them in the same order. Both work in
    the same phase where they can (user 2026-12-19: "I want the 2 tools to work together"): a piece is cleaned in a
    phase after the one it was cut in, and a piece is cut in a phase after the one the piece above it (same strip, the
    layer before) was cleaned in. One strip: the two take turns; several: while the knife cuts one strip, the nozzle
    cleans the strip cut before it."""
    pieces = [(i, k) for i in range(n_layers) for k in range(n_strips)]
    cut_at, clean_at, out = {}, {}, []
    ci = cl = 0
    while ci < len(pieces) or cl < len(pieces):
        ph = len(out)
        cut = clean = None
        if ci < len(pieces):
            i, k = pieces[ci]
            if i == 0 or clean_at.get((i - 1, k), ph) < ph:
                cut, ci = pieces[ci], ci + 1
        if cl < len(pieces) and cut_at.get(pieces[cl], ph) < ph:
            clean, cl = pieces[cl], cl + 1
        if cut:
            cut_at[cut] = ph
        if clean:
            clean_at[clean] = ph
        out.append((cut, clean))
    return out


def _wax_trail_routes(cfg, task, start, knife, vac, blade, layers, strips, over):
    """wax_layers, layers.sweep "trail" (user 2026-12-19: suction at the same time as the cut, "like a dentist"): the
    nozzle follows the knife's blade along its slice, over the wax just cut. Directions from the held blade
    (rcm.arms.<knife>.blade): the strips run along the blade's axis (z4; task.wax.first_strip on the same axis), the
    knife slices each one by moving its edge (-y4) forward across the wax, and the nozzle comes in behind the blade.
    The tools must stay >= the relative controller's gap apart (tools.threshold + coop.tip_buffer), so the nozzle
    cannot be right at the blade: SCOTS keeps it as close behind as it certifies (the pair with the most progress).
    Per piece (layer i, strip k), in order:
      knife:  over the strip's front (outside the wax) -> down to the layer's lower face -> slice layers.join_mm past
              the nozzle's first sweep point (mark "in_j": the nozzle comes in behind the blade from there; the knife
              never waits on the slice: at the lowest layer it may not stand still) -> slice on past the far rim -> up and on
              at 45 deg -> layers.knife_back "around": back to the next strip's front around its own side of the wax
              (tip at layers.back_s along the blade, height layers.back_z), waiting only for the task's order (the
              piece above the next one clean, after "clean_j"); "over": back over the wax, parked
              layers.follow_mm past the strip's far end until the nozzle is clear (after "clean_j").
      nozzle: its wait beside the strip, layers.follow_mm past the blade's tip, level with the strip's front edge, at
              the sweep height + lift, until the knife is in (after
              "in_j") -> down at the strip's front edge -> zigzag along the strip behind the blade (layers.zigzag mm to
              each side, every layers.zigzag_pitch mm) to its far edge -> up -> to its next wait (mark "clean_j")."""
    w, lay = cfg.task.wax, task.layers
    (cx, cy), R = (float(v) for v in w.center_xy), float(w.radius)
    bl = cfg.rcm.arms[knife].blade
    z4, x4 = (np.asarray(bl[k], float) / np.linalg.norm(bl[k]) for k in ("z4", "x4"))
    edge = -np.cross(z4, x4)                                       # the sharp edge: the way the blade cuts
    ax = int(np.argmax(np.abs(z4[:2])))
    if abs(abs(z4[ax]) - 1.0) > 1e-6 or abs(abs(edge[1 - ax]) - 1.0) > 1e-6:
        raise ValueError("wax_layers trail: the held blade must lie along x or y, flat, its edge along the other")
    from .geometry import wax_strip_axis
    if wax_strip_axis(cfg) != ax:
        raise ValueError("wax_layers trail: task.wax.first_strip must be on the blade's axis")
    a_hat, t_hat = np.zeros(3), np.zeros(3)
    a_hat[ax], t_hat[1 - ax] = np.sign(z4[ax]), np.sign(edge[1 - ax])
    C = np.array([cx, cy, 0.0])

    def P(s, u, z):                                                # s along the blade, u along the cut, world z
        return C + s * a_hat + u * t_hat + np.array([0.0, 0.0, z])

    out_m, lift = float(lay.get("out", 6.0)), float(lay.get("lift", 6.0))
    cut_step, sweep_step = float(lay.get("cut_step", 1.0)), float(lay.get("sweep_step", 2.0))
    above_face, edge_in, inset = float(lay.get("above_face", 2.0)), float(lay.get("edge_in", 3.0)), \
        float(lay.get("row_inset", 2.5))
    follow = float(lay["follow_mm"])
    join = float(lay.get("join_mm", follow))                       # the knife this far into the strip at the sync
    zig, pitch = float(lay.get("zigzag", 0.0)), float(lay.get("zigzag_pitch", 8.0))
    approach = float(lay.get("approach_step", TRANSFER))           # the nozzle's way in from its wait
    u_in, u_out = -R - out_m, R + out_m
    around = str(lay.get("knife_back", "over")) == "around"      # back to the next strip's front around the wax
    s_out = float(lay.get("back_s", -R - out_m))                   # its tip this far along the blade from the centre
    z_back = float(lay.get("back_z", over))                        # and at this height on the way back
    park = not around                                              # "over": parked until the nozzle is clear
    on_max = float(lay.get("exit_on_max", np.inf))                 # the way up out of a slice goes on at most this
    # far past the far rim (2026-12-21: from the lowest layer at 45 deg it ended at y 195, where the knife may not stand)
    behind = lay.get("behind_mm")                                  # 2026-12-21 (both at 30 mm/s, user: "suction with
    # the cutting"): the nozzle waits this far behind the blade's start (along the cut, on the strip's middle) and
    # sets off with the knife's slice (mark "go_j"), at the blade's speed: it cannot catch up from beside at the same
    # speed. None: the wait beside the strip (follow_mm, join_mm)

    def s_of(k):                                                   # strip k's middle, along the blade
        return (0.5 * (strips[k][0] + strips[k][1]) - C[ax]) * a_hat[ax]

    def h(s):                                                      # half the wax's chord at s, inside the rim
        return float(np.sqrt(max((R - edge_in) ** 2 - s ** 2, 0.0)))

    def tip_s(k):
        return s_of(k) + 0.5 * blade                               # the blade centred on the strip, tip ahead

    def wait_of(i, k):                                             # the nozzle's wait beside strip k, past the
        return P(tip_s(k) + follow, -h(s_of(k)), layers[i][1] + above_face + lift)     # blade's tip, at its front

    pieces = [(i, k) for i in range(len(layers)) for k in range(len(strips))]
    if bool(lay.get("trail_rule", False)):
        # 2026-12-22 (user: no waiting points; SCOTS places the tools between target points). Only target points and
        # the task's order: the knife slices each piece (and goes back around its own side, layers.knife_back
        # "around"), a piece once the one above it is clean (after "clean_j"); the nozzle sweeps each strip behind the
        # blade: it never gets ahead of it along the cut (TargetPoint.trail). Where each stands while the other works
        # is the planner's: the relative SCOTS controller keeps them >= 20 mm apart
        if not around and not (lay.get("wax_solid", False) and str(lay.get("knife_back")) == "planner"):
            raise ValueError("wax_layers trail_rule: needs layers.knife_back 'around' (or 'planner' with wax_solid)")
        kn, vc = [], []
        for j, (i, k) in enumerate(pieces):
            z0, zc = layers[i][0], layers[i][1] + above_face
            s, st = s_of(k), tip_s(k)
            u0, u1 = -h(s) + inset, h(s) - inset
            up = u_out + min(over - z0, on_max)
            if bool(lay.get("wax_solid", False)):
                # 2026-12-22 (user: SCOTS should find the way over and around itself): the uncut wax is solid for the
                # planner (coop: Coop.wax_hit), so the knife's only points on a piece are the slice's start and end
                # (both outside the rim); the way down in front of the wax and up out past it is the planner's
                # (2026-12-22, user: no way-back points either) its next slice once this piece is clean (after on the
                # next slice's start); the way back past the nozzle is the planner's (the relative SCOTS controller)
                # layers.knife_back "planner" (2026-12-22, user: no way-back points either): its next slice once the
                # last piece is clean (after on this slice's start); the way back past the nozzle is the planner's. It
                # DEADLOCKS (scratch_rcm/wax_solid3.log): the knife's way back over the wax meets the nozzle head-on
                back_planner = str(lay.get("knife_back", "around")) == "planner"
                # (until then the planner's: SCOTS and the right of way, coop.elect_on_conflict; no waiting spot)
                kn += [W(P(st, u_in, z0), cut_step, keep=True, piece=j,
                         after=f"clean_{j - 1}" if (j and back_planner) else None),
                       W(P(st, u_out, z0), cut_step, straight=True, contact=True, keep=True, piece=j)]
            else:
                kn += [W(P(st, u_in, over), TRANSFER, piece=j),
                       W(P(st, u_in, z0), cut_step, keep=True, piece=j),
                       W(P(st, u_out, z0), cut_step, straight=True, contact=True, keep=True, piece=j),
                       W(P(st, up, over), cut_step, piece=j)]                   # up and on, away from the nozzle
            if bool(lay.get("wax_solid", False)) and str(lay.get("knife_back", "around")) == "planner":
                pass                                                            # (no way-back points)
            elif j + 1 < len(pieces):                                           # back around its own side,
                kn += [W(P(s_out, up, z_back), TRANSFER, after=f"clean_{j}"),    # its next piece once this one is
                       W(P(s_out, u_in, z_back), TRANSFER)]                      # clean (so the one above it too)
            else:
                kn.append(W(P(s_out, up, z_back), TRANSFER))
            tr = (t_hat.tolist(), j, float(P(st, u_in, 0.0) @ t_hat))           # (the blade's start, world)
            # the nozzle: only the sweep's start and end (2026-12-22, user: "the blue trajectory in B should be in A");
            # how it gets from one strip's end to the next one's start is the planner's
            vc += [W(P(s, u0, zc), TRANSFER, keep=True, trail=tr),                             # the sweep's start
                   W(P(s, u1, zc), sweep_step, straight=True, keep=True, trail=tr, mark=f"clean_{j}")]   # its end: clean
        kn.append(W(start[knife], TRANSFER))
        vc.append(W(start[vac], TRANSFER))
        routes = {knife: (start[knife], kn, 0.0), vac: (start[vac], vc, 0.0)}
        return routes, {"route": "wax_layers", "layers": [list(z) for z in layers],
                        "strips": [list(s) for s in strips], "phases": [[list(p), list(p)] for p in pieces],
                        "knife": knife, "sweep": "trail", "strip_axis": ax, "trail_rule": True}
    kn, vc = [], []
    for j, (i, k) in enumerate(pieces):
        z0, zc = layers[i][0], layers[i][1] + above_face
        s, st = s_of(k), tip_s(k)
        u0, u1 = -h(s) + inset, h(s) - inset                       # the nozzle's sweep along the strip
        u_join = u0 + join
        below = f"clean_{j - len(strips)}" if (around and j >= len(strips)) else None   # the piece above: clean
        r0 = f"r_{j}" if (behind is not None and j == 0) else None   # behind: the knife waits for the nozzle
        kn += [W(P(st, u_in, over), TRANSFER, after=below, sync=r0),
               W(P(st, u_in, z0), cut_step, straight=behind is None, keep=True, mark=f"go_{j}"),   # (behind: down
               # outside the wax not on a line, so that it can brake: at 30 mm/s on the line it overshot the lowest
               # layer's height (10 mm/s less per step) and had no move left)
               *([W(P(st, u_join, z0), cut_step, straight=True, contact=True, keep=True, mark=f"in_{j}")]
                 if behind is None else []),                         # (behind: the nozzle goes with "go_j")
               W(P(st, u_out, z0), cut_step, straight=True, contact=True, keep=True),
               W(P(st, u_out + min(over - z0, on_max), over), cut_step, straight=behind is None)]   # up and on at 45 deg: moving
                                                                                # away from the nozzle behind it
        if park:
            kn.append(W(P(st, max(u_out + min(over - z0, on_max), u1 + follow), over), TRANSFER, after=f"clean_{j}"))  # parked
                                                                                # until the nozzle is out of its way
        elif behind is not None and j + 1 == len(pieces):      # behind, after the last slice: off the far side
            kn.append(W(P(s_out, u_out + min(over - z0, on_max), z_back), TRANSFER))   # toward its own side, out of the
                                                                            # nozzle's way (it may not stand there)
        elif j + 1 < len(pieces):                               # around its own side of the wax, outside the rim
            far = u_out + min(over - z0, on_max) + float(lay.get("back_wait_mm", 0.0))   # behind: it waits on the far side
            kn += [W(P(s_out, far, z_back), TRANSFER, sync=f"r_{j + 1}" if behind is not None else None),
                   W(P(s_out, u_in, z_back), TRANSFER)]                # until the nozzle is behind the next strip
        pts = [W(wait_of(i, k), TRANSFER, after=f"in_{j}"),
               W(P(s, u0, zc + lift), TRANSFER),
               W(P(s, u0, zc), sweep_step, straight=True, keep=True)]
        # a square wave along the strip: a leg along the cut, then across it to the other side, and so on (every leg
        # along a grid axis: the reach controller's moves keep to such a line; on a diagonal leg none may)
        n = max(int(np.ceil((u1 - u0) / pitch)), 1)

        def side(u, m):
            lim = float(np.sqrt(max((R - edge_in) ** 2 - u ** 2, 0.0)))
            return float(np.clip(s + zig * (-1 if m % 2 == 0 else 1), -lim, lim))

        us = np.linspace(u0, u1, n + 1)
        pts[-1] = W(P(side(u0, 0), u0, zc), sweep_step, straight=True, keep=True)          # down on the first side
        pts[-2] = W(P(side(u0, 0), u0, zc + lift), approach)                               # in, over the front
        for m, (ua, ub) in enumerate(zip(us, us[1:])):
            sa = side(max(abs(ua), abs(ub)) * np.sign(ub), m)                 # (inside the rim along the whole leg)
            pts.append(W(P(sa, ub, zc), sweep_step, straight=True, keep=True))                 # along the cut
            if m + 1 < n and zig > 0:
                pts.append(W(P(side(max(abs(ub), abs(us[min(m + 2, n)])) * np.sign(ub), m + 1), ub, zc),
                             sweep_step, straight=True, keep=True))                           # across
        if behind is not None:                                     # waits behind the blade's start, goes with it
            ub = u_in - float(behind)
            zw = zc + float(lay.get("wait_up", 0.0))               # its wait this far over the sweep height
            pts = [W(P(s, ub, zc + lift), TRANSFER),
                   W(P(s, ub, zw), TRANSFER, sync=f"r_{j}", after=f"go_{j}"),   # waits HERE: ready (the knife comes
                                                                                # in), then off with its slice
                   W(P(s, u0, zc), sweep_step, straight=True, keep=True),
                   W(P(s, u1, zc), sweep_step, straight=True, keep=True)]
        pts.append(W(P(float((pts[-1].p - C) @ a_hat), u1, zc + lift), sweep_step, straight=True))      # up
        nxt = wait_of(*pieces[j + 1]) if j + 1 < len(pieces) else np.asarray(start[vac], float)
        if behind is not None:
            nxt = P(s_of(pieces[j + 1][1]), u_in - float(behind), layers[pieces[j + 1][0]][1] + above_face + lift) \
                if j + 1 < len(pieces) else np.asarray(start[vac], float)
            ds, zr = float(lay.get("return_ds", 10.0)), zc + lift        # back along the strip it cleaned (away
            pts += [W(P(s + ds, u1, zr), TRANSFER), W(P(s + ds, u_in - float(behind), zr), TRANSFER)]   # from the knife)
        pts.append(W(nxt, TRANSFER, mark=f"clean_{j}"))
        vc += pts
    kn.append(W(start[knife], TRANSFER))
    vc.append(W(start[vac], TRANSFER))
    routes = {knife: (start[knife], kn, 0.0), vac: (start[vac], vc, 0.0)}
    return routes, {"route": "wax_layers", "layers": [list(z) for z in layers], "strips": [list(s) for s in strips],
                    "phases": [[list(p), list(p)] for p in pieces], "knife": knife, "sweep": "trail",
                    "strip_axis": ax}


def tube_cut_routes(cfg, task, start):
    """Task setup tube_cut (task_setups/tube_cut, 2026-12-30): dissect a tube held DOWN on a silicone block's top (no
    free end), the knife never cutting without the gripper holding the tube, and the tube lifted only after all the
    cutting. Two straight cuts, one on each side of it: cut A (cut.targets 1 -> 2) from the gripper's end to the far
    end, cut B (3 -> 4) from the far (empty) end toward the grip (user: "cut from the empty side ... started from
    different ends each time"). Target points only (user 2026-12-22): the knife's cut starts and ends, the gripper's
    holds and target 2 (grasp.lift_to, the pull up); jaws open and close at those points; between them each goes the
    planner's way (SCOTS).

    The gripper (user 2026-12-30: "when u get stuck during a hard crossover, you are allowed to change the gripper
    position to another backup point on the tube (and of course no cutting without gripper support)"; "dont lift at
    all before the entire cut is done ... once the cut is done, place the gripper back at the tip and lift it"):
      - holds the tube's start (grasp.point) for cut A and the far part of cut B;
      - once SCOTS certifies its backup hold (grasp.regrasp, near the far end) with the knife standing where it is in
        cut B (leave "rest"), it lets go, goes straight up off the tube (grasp.regrasp_up) and on to the backup point
        (the knife stands still meanwhile: it cuts only while held), and holds it for the rest of cut B;
      - after the last cut it lets go, goes up off the tube, back over the start and down onto it, grips it and pulls
        the tube up to grasp.lift_to. The knife goes back where it started.

    grasp.lift_hold (mm; task_setups/tube_cut_free_end, the 2026-12-29 layout, back 2026-12-31 as its own task, user:
    "can u add one more for the tube_cut_free_end?"): the tube's start hangs free off the block's front; the gripper
    grips it (grasp.point), lifts it that much straight up and holds it there (traction) while the knife makes every
    cut under it, then pulls it up to grasp.lift_to. The knife waits at its start until the tube is lifted, and goes
    back there after its last cut."""
    g, cut = task.grasp, task.cut
    arm = str(g.get("arm", "left"))
    knife = next(a for a in ARMS if a != arm)
    k = [np.asarray(t, float) for t in cut.targets]
    if len(k) % 2:
        raise ValueError("tube_cut: cut.targets must be pairs (start, end of each cut)")
    opn, hold_n = float(g.open_pct), int(round(float(g.get("hold_s", 0.0)) * 10))
    step = float(cut.get("step", SPONGE))
    n_cuts = len(k) // 2
    if task.get("turn") is not None:
        return _tube_turn_routes(cfg, task, start, arm, knife, k, step, opn, hold_n)
    if g.get("lift_hold") is not None:
        S, g2 = (np.asarray(v, float) for v in (g.point, g.lift_to))
        lifted = S + np.array([0.0, 0.0, float(g.lift_hold)])
        # cut.under (2026-12-31, user: "after the cut from both sides is done, do something similar to rope_cut, where
        # you pull and cut, but this time cut below the tube ... and only start pulling after the knife begins cutting
        # from below the tube so that it is extracted as it gets cut from below"): after the side cuts the knife goes
        # in at cut.under[0] (in a side cut's slot) and cuts under the tube through the rest (each a supported
        # stroke). The gripper holds the lifted end until the knife has reached cut.under[grasp.pull_after], then
        # pulls the tube up a little at a time (grasp.pulls [[x, y, z, k], ...]: held there until the knife has
        # reached cut.under[k]), never more than the knife has freed; last up to grasp.lift_to
        under = [np.asarray(t, float) for t in (cut.get("under") or [])]
        pulls = [(np.asarray(q[:3], float), int(q[3])) for q in (g.get("pulls") or [])] if under else []
        stroke_at = lambda j: n_cuts + j - 1                       # noqa: E731 (cut.under[j]'s stroke, j >= 1)
        first = stroke_at(int(g.get("pull_after", len(under) - 1))) if under else n_cuts - 1
        nxt = pulls[0][0] if pulls else g2
        grip = [W(S, TRANSFER, keep=True), W(S, jaw=0.0, dwell=CLOSE, contact=True),
                W(lifted, TRANSFER, straight=True, contact=True, mark="lifted"),
                W(lifted, contact=True, hold=0, leave=("done", first, nxt.tolist()))]
        for j, (Pp, kk) in enumerate(pulls):
            nxt = pulls[j + 1][0] if j + 1 < len(pulls) else g2
            grip.append(W(Pp, TRANSFER, contact=True, hold=first + 1 if j == 0 else stroke_at(pulls[j - 1][1]) + 1,
                          leave=("done", stroke_at(kk), nxt.tolist())))
        grip += [W(g2, TRANSFER, contact=True), W(g2, dwell=hold_n, contact=True)]
        # the knife stays where it starts until the tube is lifted (standing at cut A's start it left the gripper's
        # way down to the start 2.9 mm, 2026-12-29); after its last cut back where it started (standing at the cut's
        # end its shaft lay across the gripper's pull up)
        kn = [W(start[knife], TRANSFER, after="lifted")]
        for i in range(n_cuts):
            kn += [W(k[2 * i], step, keep=True),
                   W(k[2 * i + 1], step, straight=True, contact=True, keep=True, stroke=i)]
            kn += _knife_exit(cfg, cut, k[2 * i + 1], step)
        if under:
            kn += [W(under[0], step, keep=True)]
            kn += [W(q, step, straight=True, contact=True, keep=True, stroke=n_cuts + j) for j, q in enumerate(under[1:])]
        kn.append(W(start[knife], TRANSFER))
        routes = {arm: (start[arm], grip, opn), knife: (start[knife], kn, 0.0)}
        return routes, {"route": "tube_cut", "arm": arm, "gripper_targets": [S.tolist(), lifted.tolist(), g2.tolist()],
                        "gripper_backup": None, "knife_targets": [p.tolist() for p in k]}
    S, g2, Bk = (np.asarray(v, float) for v in (g.point, g.lift_to, g.regrasp))
    c = n_cuts - 1
    up = np.array([0.0, 0.0, float(g.get("regrasp_up", 0.0))])   # (mm) the open jaws off the tube between holds
    # straight up off the tube (the open jaws slid along its top), then SCOTS's way to the next hold
    off_tube = (lambda a: [W(a + up, TRANSFER, straight=True)]) if up[2] > 0 else (lambda a: [])
    onto_start = ([W(S + up, TRANSFER), W(S, TRANSFER, straight=True, keep=True)] if up[2] > 0 else
                  [W(S, TRANSFER, keep=True)])                    # (down onto the tip from over it, not along the tube)
    grip = ([W(S, TRANSFER, keep=True),
             W(S, jaw=0.0, dwell=CLOSE, contact=True, hold=0, leave=("rest", c, Bk.tolist())),
             W(S, jaw=opn, dwell=CLOSE, contact=True)] + off_tube(S)
            + [W(Bk, TRANSFER, keep=True),
               W(Bk, jaw=0.0, dwell=CLOSE, contact=True, hold=c, leave=("done", c, S.tolist())),
               W(Bk, jaw=opn, dwell=CLOSE, contact=True)] + off_tube(Bk)
            + onto_start + [W(S, jaw=0.0, dwell=CLOSE, contact=True),
                            W(g2, TRANSFER, contact=True), W(g2, dwell=hold_n, contact=True)])
    kn = []
    for i in range(n_cuts):
        kn += [W(k[2 * i], step, keep=True),
               W(k[2 * i + 1], step, straight=True, contact=True, keep=True, stroke=i)]
        if cut.get("exit_up"):
            # (2026-12-30, tube_cut cuts 20 mm from the tube) out of the slot straight up first, to exit_up mm over
            # the block: from a cut's end the next point lies across the block, rising in the slot brings the knife
            # no closer to it, and it stood at the slot's end (stuck at 31.2 s, z 80.8 under the block's top 82)
            top = float(cfg.task.rope_box.z[1]) + float(cut.exit_up)
            kn.append(W(np.array([k[2 * i + 1][0], k[2 * i + 1][1], top]), step, keep=True))
    kn.append(W(start[knife], TRANSFER))   # then back where it started (its way out is SCOTS's)
    routes = {arm: (start[arm], grip, opn), knife: (start[knife], kn, 0.0)}
    return routes, {"route": "tube_cut", "arm": arm, "gripper_targets": [S.tolist(), g2.tolist()],
                    "gripper_backup": Bk.tolist(), "knife_targets": [p.tolist() for p in k]}


def wax_layers_routes(cfg, task, start):
    """Task setup wax_layers (task_setups/wax_layers): a wax cylinder removed layer by layer, top first, each layer in
    task.wax.passes strips along y (geometry.wax_strips). The knife slices a strip horizontally at the layer's lower
    face (straight, along x, from outside the wax on its own side to outside the far side; its blade centred on the
    strip), lifts out and goes on to its next pass. The suction nozzle comes over a cut strip, sweeps it just above the
    cut face and lifts out: layers.sweep "along" in rows along x (from the rim inward, in and out on its own side), or
    "across" in short columns across the strip from the knife's side of the wax to its own (ahead of the knife's
    slice, which runs the same way beside it: the knife follows behind).
    The two work AT THE SAME TIME (wax_schedule): while the knife cuts a strip the nozzle cleans the one cut before.
    Each phase ends at a barrier (sync "phase_k": both back where they wait); within a phase SCOTS chooses both arms'
    moves together, and where their ways cross, the one closest to its goal goes first and the other makes way
    (coop.py)."""
    from . import tools
    from .geometry import wax_layers, wax_strips
    from .instrument import Geometry
    w, lay = cfg.task.wax, task.layers
    knife = str(lay.get("knife", "right"))
    vac = next(a for a in ARMS if a != knife)
    (cx, cy), R = (float(v) for v in w.center_xy), float(w.radius)
    out_m, lift = float(lay.get("out", 6.0)), float(lay.get("lift", 20.0))
    cut_step, sweep_step = float(lay.get("cut_step", 1.0)), float(lay.get("sweep_step", 2.0))
    above_face = float(lay.get("above_face", 2.0))           # the nozzle this high over the layer's top while sweeping
    n_rows, inset = int(lay.get("rows_per_strip", 4)), float(lay.get("row_inset", 2.5))
    edge_in, back = float(lay.get("edge_in", 3.0)), float(lay.get("stage_back", 0.0))
    blade = float(Geometry.from_config(cfg, knife).e)         # the blade's length along -y (tip at its low-y end)
    side = -1.0 if float(np.asarray(start[knife])[0]) < cx else 1.0      # the knife comes in from its own side (x)
    vside = 1.0 if float(np.asarray(start[vac])[0]) >= cx else -1.0      # the nozzle works from its own side
    layers, strips = wax_layers(cfg), wax_strips(cfg)
    x_in, x_out = cx + side * (R + out_m), cx - side * (R + out_m)

    over = float(lay.get("over_z", float(w.z[1]) + 4.0))      # the knife's height for its way back over the wax
    if str(lay.get("sweep", "along")) == "trail":
        return _wax_trail_routes(cfg, task, start, knife, vac, blade, layers, strips, over)

    def ty_of(k):
        return 0.5 * (strips[k][0] + strips[k][1]) - 0.5 * blade               # blade centred on the strip

    def stage(k):
        return [x_in + side * back, ty_of(k), over]                             # beside the wax on the knife's side

    def cut_points(i, k):
        z0, ty = layers[i][0], ty_of(k)
        return [W([x_in, ty, over], cut_step, straight=True, keep=True),
                W([x_in, ty, z0], cut_step, straight=True, keep=True),                      # down beside it
                W([x_out, ty, z0], cut_step, straight=True, contact=True),       # the slice, across the wax
                W([x_out, ty, over], cut_step, straight=True)]                   # up out of it, over the wax top

    def rows(k):
        a, b = strips[k]
        ys = np.linspace(a + inset, b - inset, n_rows) if n_rows > 1 else np.array([0.5 * (a + b)])
        if abs(b - (cy + R)) < abs(a - (cy - R)):                 # from the rim inward
            ys = ys[::-1]
        out = []
        for j, y in enumerate(ys):
            half = max(float(np.sqrt(max(R ** 2 - (y - cy) ** 2, 0.0))) - edge_in, 0.0)
            ends = (cx + vside * half, cx - vside * half)
            out.append((ends if j % 2 == 0 else ends[::-1], float(y)))
        return out

    def cols(k):
        # sweep "across" (user 2026-12-19: overlap more instead of waiting): short columns across the strip (along y),
        # from the knife's side of the wax to the nozzle's, so the nozzle works ahead of the knife's slice (which runs
        # the same way, beside it) and the knife follows behind instead of the two meeting head on
        a, b = strips[k]
        lo, hi = a + inset, b - inset
        step = float(lay.get("col_step", (hi - lo) / max(n_rows - 1, 1)))
        x0, x1 = cx + side * (R - edge_in), cx + vside * (R - edge_in)
        n = max(int(np.ceil(abs(x1 - x0) / step)) + 1, 2)
        out = []
        for x in np.linspace(x0, x1, n):
            h = float(np.sqrt(max(R ** 2 - (x - cx) ** 2, 0.0))) - edge_in
            ya, yb = max(lo, cy - h), min(hi, cy + h)
            if yb - ya < 1.0:                                      # (the rim's tip: no wax of this strip there)
                continue
            out.append(((ya, yb) if len(out) % 2 == 0 else (yb, ya), float(x)))
        return out

    across = str(lay.get("sweep", "along")) == "across"
    # (across) the knife starts its pass once the nozzle is this far along the wax from the knife's way in (x_in):
    # the two tools' gap (tools.threshold + coop.tip_buffer) by default
    follow = float(lay.get("follow_mm", tools.threshold(cfg) + float((task.get("coop") or {}).get("tip_buffer", 0.0))))

    def clean_points(i, k, tag=None):
        zc = layers[i][1] + above_face
        if across:
            cc = cols(k)
            pts = []
            for j, ((ya, yb), x) in enumerate(cc):
                m = tag if tag and (x - x_in) * vside >= follow and not any(w.mark for w in pts) else None
                pts += [W([x, ya, zc], sweep_step, straight=(j == 0), keep=True, mark=m),
                        W([x, yb, zc], sweep_step, straight=True, keep=True)]
            if tag and not any(w.mark for w in pts):              # (never ahead enough: once it is done)
                pts[-1].mark = tag
            top = [W([cc[0][1], cc[0][0][0], zc + lift], TRANSFER)]
            end = pts[-1].p
            return top + pts + [W([end[0], end[1], zc + lift], sweep_step, straight=True)]           # up
        rr = rows(k)
        pts = []
        for j, ((xa, xb), y) in enumerate(rr):
            pts += [W([xa, y, zc], sweep_step, straight=(j == 0), keep=True),
                    W([xb, y, zc], sweep_step, straight=True, keep=True)]
        last = rr[-1]
        if (last[0][1] - cx) * vside < 0:                         # ended on the far side: back along its row
            pts.append(W([last[0][0], last[1], zc], sweep_step, straight=True, keep=True))
        top = [W([rr[0][0][0], rr[0][1], zc + lift], TRANSFER)]
        end = pts[-1].p
        return top + pts + [W([end[0], end[1], zc + lift], sweep_step, straight=True)]           # up

    # each phase ends at a barrier (sync "phase_k"): each arm back where it waits (the knife on its own side, above the
    # wax; the nozzle in front of it), clear of the other's work; the next phase starts when both are there
    phases = wax_schedule(len(layers), len(strips))
    kn, vc = [], []
    if across:
        # no barriers (user 2026-12-19: overlap more instead of waiting): only the task's real order, one-sided
        # (TargetPoint mark / after). The nozzle cleans a piece once the knife is out of it (mark "out_k" at the
        # knife's lift at the far side); the knife starts its next pass once the nozzle, cleaning the strip beside it,
        # is ahead of it (mark "ahead_k": also the piece above is clean by then). Each waits where it waits.
        # the knife waits a little above its start (layers.knife_wait_up): its start is over the -x end of the high-y
        # strip, where the nozzle begins that strip (the relative controller's margin there: 29.2 mm at 160, 34.2 at 167)
        k_wait = np.asarray(start[knife], float) + [0.0, 0.0, float(lay.get("knife_wait_up", 0.0))]
        for ph, (cut, clean) in enumerate(phases):
            ahead = f"ahead_{ph + 1}" if (cut and clean) else None
            if clean:
                vc.append(W(start[vac], TRANSFER, after=f"out_{ph}"))
                vc += clean_points(*clean, tag=ahead)
                vc.append(W(start[vac], TRANSFER))
            if cut:
                kn.append(W(k_wait, TRANSFER, after=ahead))
                pts = cut_points(*cut)
                pts[-1].mark = f"out_{ph + 1}"
                kn += [W(stage(cut[1]), TRANSFER)] + pts
        kn.append(W(start[knife], TRANSFER))
        routes = {knife: (start[knife], kn, 0.0), vac: (start[vac], vc, 0.0)}
        return routes, {"route": "wax_layers", "layers": [list(z) for z in layers], "strips": [list(s) for s in strips],
                        "phases": [[list(c) if c else None, list(v) if v else None] for c, v in phases],
                        "knife": knife}
    for ph, (cut, clean) in enumerate(phases):
        tag = f"phase_{ph + 1}" if ph + 1 < len(phases) else None
        kn += ([W(stage(cut[1]), TRANSFER)] + cut_points(*cut)) if cut else []
        kn.append(W(start[knife], TRANSFER, sync=tag))
        vc += clean_points(*clean) if clean else []
        vc.append(W(start[vac], TRANSFER, sync=tag))
    kn.append(W(start[knife], TRANSFER))
    vc.append(W(start[vac], TRANSFER))
    routes = {knife: (start[knife], kn, 0.0), vac: (start[vac], vc, 0.0)}
    return routes, {"route": "wax_layers", "layers": [list(z) for z in layers], "strips": [list(s) for s in strips],
                    "phases": [[list(c) if c else None, list(v) if v else None] for c, v in phases], "knife": knife}


def _tube_turn_routes(cfg, task, start, arm, knife, k, step, opn, hold_n):
    """tube_cut_free_end with tasks.<t>.turn (2026-12-31, user: "the knife should be horizontal and below the tube in
    the last section, and the cutting and pulling can happen together. The gripper should only have 2 target points:
    where it grasps and the last lifted point. For the sideways cut, ... it starts the cut from different ends each
    time"). Two phases on one run (nova2scots/turn.py, task.phase); target points only (user 2026-12-31: "i want
    target points to be minimal so that scots plans in between"):
      1  the gripper grasps the tube's free end (grasp.point) and holds it there; the knife (wrist straight) stands
         where it starts until then (coop.after_where_it_is), makes the two side cuts, each a supported stroke, cut A
         from the tube's start, cut B from its far end (cut.targets), then goes to turn.at, where its wrist turns the
         blade flat (turn.blade)
      2  the flat blade cuts under the whole tube (cut.under: its start 3 mm in the block, its end out of the block's
         back; a stroke the gripper need not hold for). Its way in is SCOTS's: through the block's front face along
         the cut's line (TargetPoint.entry "back"), the blade kept off the tube (chains.blade_tube_gap), so under the
         tube's hanging end. The gripper holds until the blade has reached the cut's start (mark "under"), then pulls
         the tube straight to grasp.lift_to at grasp.pull_step mm per step while the blade cuts, and holds it there.
         The knife's last point is the cut's end."""
    g, cut, tr = task.grasp, task.cut, task.turn
    S, g2, T = (np.asarray(v, float) for v in (g.point, g.lift_to, tr.at))
    n_cuts = len(k) // 2
    if int(task.get("phase", 1)) == 1:
        grip = [W(S, TRANSFER, keep=True),
                W(S, jaw=0.0, dwell=CLOSE, contact=True, mark="held", hold=0, leave=("done", n_cuts - 1, S.tolist())),
                W(S, contact=True, after="turned")]
        kn = []                                 # (coop.after_where_it_is: it stands where it starts until "held")
        for i in range(n_cuts):
            kn += [W(k[2 * i], step, keep=True, after="held" if i == 0 else None),
                   W(k[2 * i + 1], step, straight=True, contact=True, keep=True, stroke=i)]
        kn.append(W(T, TRANSFER, keep=True, mark="turned"))
        routes = {arm: (start[arm], grip, opn), knife: (start[knife], kn, 0.0)}
        return routes, {"route": "tube_cut", "arm": arm, "phase": 1, "gripper_targets": [S.tolist(), g2.tolist()],
                        "knife_targets": [p.tolist() for p in k] + [T.tolist()]}
    U = [np.asarray(t, float) for t in cut.under]
    if len(U) != 2:
        raise ValueError("tube_cut turn: cut.under = [its start in the block, its end out of the block's back]")
    grip = [W(S, contact=True, after="under"),
            W(g2, float(g.get("pull_step", TRANSFER)), straight=True, contact=True),
            W(g2, dwell=hold_n, contact=True)]
    kn = [W(U[0], step, keep=True, mark="under"),
          W(U[1], step, straight=True, contact=True, keep=True, stroke=0, pull=True, entry="back")]
    routes = {arm: (start[arm], grip, 0.0), knife: (start[knife], kn, 0.0)}
    return routes, {"route": "tube_cut", "arm": arm, "phase": 2, "gripper_targets": [S.tolist(), g2.tolist()],
                    "knife_targets": [p.tolist() for p in U]}


def _knife_exit(cfg, cut, p, step):
    """(cut.exit_up) the knife's point straight up out of its slot, exit_up mm over the block (see tube_cut_routes)."""
    if not cut.get("exit_up"):
        return []
    return [W(np.array([p[0], p[1], float(cfg.task.rope_box.z[1]) + float(cut.exit_up)]), step, keep=True)]


def excision_routes(cfg, task, start):
    """Task margin_excision (2026-12-30, user: tasks 3 and 5, "minimize target points to keep it as realistic as
    possible"): cut a square margin around a lesion in the silicone block, the gripper holding the specimen, then lift
    it out. Target points only: the knife's corners (cut.path: the first is its way in, from straight above; every next
    one a supported stroke along a side, no exit between them), its exit up and its start; the gripper's hold on the
    specimen's top (grasp.point, all the sides) and the lift (grasp.lift_to, once the last side is cut).

    With grasp.edge (2026-12-30, user: "the gripper maybe should support in the center of the square being cut, if the
    tools will collide it can change positions similar to tube cut, but then after it is done, the gripper lifts the
    flap, and the knife dissects it horizontally as if to remove the layer"): the gripper presses on the square's
    centre (grasp.point) for the sides; from side grasp.regrasp_from on it holds at its backup point (grasp.regrasp;
    it moves there with the knife standing at the corner, as tube_cut). Then it takes the specimen's edge
    (grasp.edge), lifts it (grasp.lift_to) and holds it while the knife cuts under it at the margin's depth
    (cut.under: its points, every one a supported stroke, in rows across the square away from the lifted edge). Last
    it lifts the freed layer away (grasp.away) and the knife goes back where it started."""
    g, cut = task.grasp, task.cut
    arm = str(g.get("arm", "left"))
    knife = next(a for a in ARMS if a != arm)
    G, up = (np.asarray(v, float) for v in (g.point, g.lift_to))
    path = [np.asarray(t, float) for t in cut.path]
    opn, hold_n = float(g.open_pct), int(round(float(g.get("hold_s", 0.0)) * 10))
    step = float(cut.get("step", SPONGE))
    last = len(path) - 2
    kn = [W(path[0], step, keep=True)]
    kn += [W(q, step, straight=True, contact=True, keep=True, stroke=i) for i, q in enumerate(path[1:])]
    if g.get("edge") is not None:
        E, away = np.asarray(g.edge, float), np.asarray(g.away, float)
        under = [np.asarray(t, float) for t in cut.under]
        rise = np.array([0.0, 0.0, float(g.get("regrasp_up", 10.0))])  # the open jaws straight up off the silicone
        n_side = len(path) - 1
        last_u = n_side + len(under) - 2
        # the pressing holds: (point, first stroke it supports); grasp.holds (2026-12-31, user: "place the gripper on
        # the square flap at any position that will allow the knife to cut 3 sides ... for the 4th side, you can change
        # the gripper position"): [[x, y, z, stroke], ...]; a next hold on the same stroke = a change in the middle of
        # it (as tube_cut: once that hold is clear of the rest of the stroke from where the knife stands)
        if g.get("holds"):
            holds = [(np.asarray(h[:3], float), int(h[3])) for h in g.holds]
        else:
            r0 = int(g.get("regrasp_from", n_side))
            holds = [(G, 0)] + ([(np.asarray(g.regrasp, float), r0)] if r0 < n_side else [])
        grip = []
        for j, (Hp, s0) in enumerate(holds):
            if j + 1 < len(holds):
                nxt, s1 = holds[j + 1]
                leave = ("rest", s1, nxt.tolist()) if s1 == s0 else ("done", s1 - 1, nxt.tolist())
            else:
                leave = ("done", n_side - 1, E.tolist())
            grip += ([W(Hp, TRANSFER, keep=True)] if j == 0 else [W(Hp + rise, TRANSFER), W(Hp, TRANSFER, straight=True, keep=True)])
            grip += [W(Hp, jaw=0.0, dwell=CLOSE, contact=True, hold=s0, leave=leave),
                     W(Hp, jaw=opn, dwell=CLOSE, contact=True), W(Hp + rise, TRANSFER, straight=True)]
        # (2026-12-31) to the edge the planner's own way (from over it: stuck 8 mm short of E + rise at 88.3 s)
        grip += [W(E, TRANSFER, keep=True), W(E, jaw=0.0, dwell=CLOSE, contact=True)]
        # the peel (2026-12-31, user: "if you lift from one side, a little bit that you are lifting should be lifted, not
        # the whole thing"): grasp.lifts [[x, y, z, k], ...]: the edge held at each in turn, a little higher and further
        # back as the knife frees more of the layer; the gripper moves on once the knife has reached cut.under[k]
        # (the end of the row it holds for: stroke n_side + k - 1). Without lifts: one lift, grasp.lift_to
        lifts = [(np.asarray(l[:3], float), int(l[3])) for l in g.lifts] if g.get("lifts") else [(up, len(under) - 1)]
        for j, (Lp, k) in enumerate(lifts):
            last_j = j + 1 == len(lifts)
            nxt = away if last_j else lifts[j + 1][0]
            grip.append(W(Lp, TRANSFER, contact=True, mark="lifted" if j == 0 else None,
                          hold=n_side if j == 0 else n_side + lifts[j - 1][1],
                          leave=("done", last_u if last_j else n_side + k - 1, nxt.tolist())))
        grip += [W(away, TRANSFER, contact=True), W(away, dwell=hold_n, contact=True)]
        # (2026-12-31) the knife out of its last side and back to its start while the gripper takes the edge (at the
        # corner it stood in the way: -2.5 mm, stuck at 87.3 s); back in, from straight above the first row's start,
        # once the layer is lifted
        kn += _knife_exit(cfg, cut, path[-1], step) + [W(start[knife], TRANSFER), W(under[0], step, keep=True, after="lifted")]
        kn += [W(q, step, straight=True, contact=True, keep=True, stroke=n_side + i) for i, q in enumerate(under[1:])]
        end = under[-1]
        targets = [G.tolist(), E.tolist(), up.tolist(), away.tolist()]
    elif bool(cut.get("last_under_traction", False)):
        # (2026-12-30) the last side cut with the specimen lifted (grasp.lift_to, held there): the gripper's shaft leans
        # over the far side, where the instruments crossed (2.4 mm at best with the plug held down, limit 4)
        grip = [W(G, TRANSFER, keep=True),
                W(G, jaw=0.0, dwell=CLOSE, contact=True, hold=0, leave=("done", last - 1, up.tolist())),
                W(up, TRANSFER, contact=True, hold=1, leave=("done", last, up.tolist())),
                W(up, dwell=hold_n, contact=True)]
        end, targets = path[-1], [G.tolist(), up.tolist()]
    else:
        grip = [W(G, TRANSFER, keep=True),
                W(G, jaw=0.0, dwell=CLOSE, contact=True, hold=0, leave=("done", last, up.tolist())),
                W(up, TRANSFER, contact=True), W(up, dwell=hold_n, contact=True)]
        end, targets = path[-1], [G.tolist(), up.tolist()]
    kn += _knife_exit(cfg, cut, end, step) + [W(start[knife], TRANSFER)]
    routes = {arm: (start[arm], grip, opn), knife: (start[knife], kn, 0.0)}
    return routes, {"route": "excision", "arm": arm, "gripper_targets": targets,
                    "knife_targets": [q.tolist() for q in path + [np.asarray(t, float) for t in (cut.get("under") or [])]]}


def scoring_routes(cfg, task, start):
    """Task scoring (2026-12-30, user: task 5, "scoring under retraction"): the gripper takes the free edge of a soft
    flap lying over the pad (grasp.point), swings it aside and holds it there (grasp.aside); only then does the knife
    come in (after "retracted") and score its lines (cut.lines: start, end of each; a supported stroke each, in from
    straight above, out straight up); after the last line the gripper lays the flap back (grasp.point), lets go and
    goes up. Target points only; the ways between them are SCOTS's."""
    g, cut = task.grasp, task.cut
    arm = str(g.get("arm", "left"))
    knife = next(a for a in ARMS if a != arm)
    F, A = (np.asarray(v, float) for v in (g.point, g.aside))
    opn = float(g.open_pct)
    lines = [[np.asarray(t, float) for t in ln] for ln in cut.lines]
    step = float(cut.get("step", SPONGE))
    last = len(lines) - 1
    F_up = F + np.array([0.0, 0.0, float(g.get("up", 15.0))])
    grip = [W(F, TRANSFER, keep=True), W(F, jaw=0.0, dwell=CLOSE, contact=True),
            W(A, TRANSFER, contact=True, mark="retracted", hold=0, leave=("done", last, F.tolist())),
            W(F, TRANSFER, contact=True), W(F, jaw=opn, dwell=CLOSE, contact=True), W(F_up, TRANSFER, straight=True)]
    kn = []
    for i, (s0, s1) in enumerate(lines):
        kn += [W(s0, step, keep=True, after="retracted" if i == 0 else None),
               W(s1, step, straight=True, contact=True, keep=True, stroke=i)] + _knife_exit(cfg, cut, s1, step)
    kn.append(W(start[knife], TRANSFER))
    routes = {arm: (start[arm], grip, opn), knife: (start[knife], kn, 0.0)}
    return routes, {"route": "scoring", "arm": arm, "gripper_targets": [F.tolist(), A.tolist()],
                    "knife_targets": [q.tolist() for ln in lines for q in ln]}

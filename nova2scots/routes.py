"""
Per-arm routes for the collaborative planner (nova2scots/coop.py), built from each task's own section in
config/params.yaml (the same points as the earlier scripted versions: swap start / goal, side_cut passes and grip
points, probe points). Only the TASK's order is fixed here (sync tags: the gripper holds the sponge before the knife
slices, the knife is out before the gripper lets go, the gripper assists while the knife probes); who moves first,
who waits and who makes way for whom is left to the joint game (coop.py), as in the Franka project.

    routes, info = build_routes(cfg, task, controllers)     # {arm: (start, [Waypoint], jaw0)}, report info

Speeds: TRANSFER = 2 mm per 0.1 s step per axis (20 mm/s; the safety controllers' speed zones still cap it), SPONGE =
1 mm per step (10 mm/s, the sponge-zone speed) for every move near or in the sponge. Contact = the arm presses or
cuts the sponge on that segment and while waiting at its end: it never makes way there.
"""

import numpy as np

from .coop import Waypoint as W

ARMS = ("right", "left")
TRANSFER, SPONGE = 3.0, 3.0         # mm per 0.1 s step = 30 mm/s per axis, in the air AND in the sponge (user 2026-11-30;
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
    raise ValueError(f"unknown coop route {kind!r}")


def _slices(sc, passes, z, x0, last_sync=None):
    """Knife waypoints from (x0, y_out, z): each pass in to y_in and back out (strokes times), straight, in contact;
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
        out += [W([x, ys, z], SPONGE, straight=True, contact=True), W([x, y_in, z], SPONGE, straight=True, contact=True),
                W([x, y_in, hz], SPONGE, straight=True)]
    out[-1].sync = last_sync
    return out


def side_cut_routes(cfg, task, start):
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
    info = {"route": f"side_cut ({g.when}{', regrip' if g.get('regrip') else ''})"}
    if g.when == "hold" and g.get("regrip"):
        # T7: the gripper presses the FRONT while the knife cuts the back part, lets go once the knife reaches
        # release_y (its retreat path), presses AGAIN behind the knife (regrip.point) before the knife cuts past
        # regrip.engage_y, and holds until the knife is through; the knife returns through its own cut
        rg = g.regrip
        x, y_in = float(passes[0]["x"]), float(passes[0]["y_in"])
        knife += [W([x, g.release_y, z], SPONGE, straight=True, contact=True, sync="release"),
                  W([x, rg.engage_y, z], SPONGE, straight=True, contact=True, sync="regripped"),
                  W([x, y_in, z], SPONGE, straight=True, contact=True, sync="through")]
        knife += [W(w, SPONGE, straight=True, contact=True) for w in sc.knife_return]
        knife += [W(start["right"], SPONGE, straight=True)]
        gstep = float(g.get("retreat_step", SPONGE))
        grip = [W([*approach[:2], hz], TRANSFER, jaw=open_pct), W(approach, SPONGE, straight=True),
                W(grip_pt, SPONGE, straight=True, contact=True),
                W(grip_pt, jaw=0.0, dwell=CLOSE, contact=True, sync="held"),
                W(grip_pt, contact=True, sync="release")]
        grip += [W(w, SPONGE if i == 0 else gstep, straight=(i == 0)) for i, w in enumerate(g.retreat)]
        grip += [W(w, gstep) for w in rg.get("path", [])]
        grip += [W(rg.point, SPONGE, straight=True, contact=True, sync="regripped"),
                 W(rg.point, contact=True, sync="through")]
        grip += [W(w, SPONGE if i == 0 else gstep, straight=(i == 0)) for i, w in enumerate(rg.leave)]
        grip += [W(start["left"], TRANSFER)]
        return {"right": (start["right"], knife, 0.0), "left": (start["left"], grip, 0.0)}, info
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
        if back_cut:
            hold_b = W(grip_pt, contact=True, sync="back")
            hold_b.support = True
            grip += [hold_b]
        grip += [W(grip_pt, contact=True, sync="out")] if (lift_out and not back_cut) else []
        grip += [W(approach, SPONGE, straight=True), W(start["left"], TRANSFER)]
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
        grip += [W(last, jaw=open_pct, dwell=CLOSE), W([*approach[:2], last[2]], SPONGE, straight=True),
                 W([*approach[:2], hz], SPONGE, straight=True), W(start["left"], TRANSFER, jaw=0.0)]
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

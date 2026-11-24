"""
T2 dry version (tasks.probe, mode: probe): the knife visits 2-4 sponge points in order while the gripper assists;
at each point the knife descends to the LOWEST CERTIFIED height above that point and goes straight back up. It does
not enter the sponge: with the current error budget (tip 8 mm CAD, sponge pose 5, cell 5, one step 1) the safety
controller's depth limit lies above the sponge top (README, 2026-11-16).

    paths = probe_paths(cfg, task)        # {arm: {p, u, t}}, world mm, 0.1 s nodes, whole mm per axis per step

Per point: (1) TRANSFER, both arms at the same time (straight lines, constant speed, same duration; every step
moves, since a hold is not certified in every cell): knife to (px, py, hover_z), gripper to an assist position
85-100 mm from the point where it may hold still (certified zero input); (2) PROBE: knife straight down at 1 mm per
step (10 mm/s, the sponge-zone speed) to the lowest height whose whole descent AND whole ascent are certified by
the knife's safety controller, then straight back up (no stop at the bottom); the gripper holds. At the end both
return to the start. plan.check then checks the whole sequence like any plan (tips, shafts, pole, camera,
keep-outs, IK, joint limits, every input certified).

Where the knife can probe (2026-11-16 map, held tool orientation, CAD tips): over the sponge only its back-left
corner (x ~301-317, y ~284-299), down to z 72 (6 mm above the top); elsewhere the knife arm's reach limits leave no
certified way down and back up.
"""

import numpy as np

from .geometry import arm_offset

ARMS = ("right", "left")
UP = np.array([0.0, 0.0, 1.0])


def _move(a, b, step, n=None):
    """Whole-mm nodes from a to b (exclusive of a, inclusive of b) on a straight line at constant speed: n steps
    (default: the largest axis distance / step). Every step moves (no zero input in transit: a hold is not certified
    in every cell)."""
    a, b = np.round(np.asarray(a, float)), np.round(np.asarray(b, float))
    d = np.max(np.abs(b - a))
    if d == 0:
        return np.empty((0, 3))
    n = n or max(1, int(np.ceil(d / step)))
    return np.round(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])


def _glide(a, b, k, away_xy=None):
    """k whole-mm nodes from a to b (exclusive of a) that MOVE on every step (no stop-go): when b is closer than k
    steps (Chebyshev, 1 mm per axis per step), the path dips straight DOWN through a waypoint below the midpoint,
    just deep enough to use all k steps (a sideways bend left the certified region; 2026-11-19)."""
    a, b = np.round(np.asarray(a, float)), np.round(np.asarray(b, float))
    cheb = lambda v: float(np.max(np.abs(v)))                                   # noqa: E731
    if cheb(b - a) >= k:
        return _move(a, b, 1.0, k)
    mid = np.round((a + b) / 2)
    for h in np.arange(0.0, 400.0, 1.0):
        w = mid - np.array([0.0, 0.0, h])
        if cheb(w - a) + cheb(b - w) >= k:
            break
    n1 = max(1, min(int(cheb(w - a)), k - int(cheb(b - w))))
    return np.vstack([_move(a, w, 1.0, n1), _move(w, b, 1.0, k - n1)])


def _certified(ctrl, cfg, arm, x, u):
    safe = ctrl.safe_inputs(np.asarray(x, float) + arm_offset(cfg, arm))
    return bool(len(safe)) and bool(np.any(np.all(np.isclose(safe, u), axis=1)))


def lowest_certified_z(cfg, ctrl, xy, top_z, floor_z, dt=0.1):
    """The lowest z (whole mm) above (x, y) such that every 1 mm step down from top_z to it AND every 1 mm step back
    up to top_z is certified for the knife (inputs (0, 0, -/+10)). None if no step down is."""
    down, up = np.array([0.0, 0.0, -10.0]), np.array([0.0, 0.0, 10.0])
    best = None
    z = float(top_z)
    while z > floor_z and _certified(ctrl, cfg, "right", (xy[0], xy[1], z), down):
        low = z - 1.0
        if all(_certified(ctrl, cfg, "right", (xy[0], xy[1], zz), up) for zz in np.arange(low, top_z, 1.0)):
            best = low
        z -= 1.0
    return best


def assist_position(cfg, ctrl, point, pr):
    """The configured assist position if the gripper may hold still there (certified zero input), else the nearest
    candidate 85-100 mm from the point (directions -30..180 deg, assist_z) where it may."""
    zero = np.zeros(3)
    base = np.array([point[0] + pr.assist_offset_xy[0], point[1] + pr.assist_offset_xy[1], pr.assist_z])
    cands = [base] + [np.array([point[0] + r * np.cos(a), point[1] + r * np.sin(a), pr.assist_z])
                      for r in (88.0, 85.0, 92.0, 96.0, 100.0) for a in np.radians(np.arange(-30, 181, 5))]
    cands = [np.round(c) for c in cands]
    for c in sorted(cands, key=lambda c: float(np.linalg.norm(c - base))):
        if _certified(ctrl, cfg, "left", c, zero):
            return c
    return None


def probe_paths(cfg, task, controllers=None, dt=0.1):
    pr = task.probe
    if controllers is None:
        from . import synthesis
        controllers = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ARMS}
    step = float(pr.transfer_speed) * dt                       # mm per 0.1 s step on the transfers
    start = {a: np.round(np.asarray(task[f"start_{a}"], float)) for a in ARMS}
    pos = dict(start)
    seq = {a: [start[a][None, :]] for a in ARMS}
    report = []
    bottoms = []                                               # (node index of each probe's bottom, assist position)

    def transfer(to):
        n = max(max(1, int(np.ceil(np.max(np.abs(np.round(to[a]) - pos[a])) / step))) for a in ARMS)
        for a in ARMS:
            seg = _move(pos[a], to[a], step, n)
            seq[a].append(seg if len(seg) else np.repeat(pos[a][None, :], n, axis=0))
            pos[a] = np.round(np.asarray(to[a], float))

    for px, py in [tuple(p) for p in pr.points[: int(pr.n_points)]]:
        assist = assist_position(cfg, controllers["left"], (px, py), pr)
        if assist is None:
            raise RuntimeError(f"probe: no assist position with a certified hold for ({px:g}, {py:g})")
        transfer({"right": (px, py, pr.hover_z), "left": assist})
        floor = float(cfg.task.sponge.top_z) - float(cfg.task.sponge.d_max)      # the depth limit (never below)
        low = lowest_certified_z(cfg, controllers["right"], (px, py), pr.hover_z, floor, dt)
        if low is None:
            raise RuntimeError(f"probe: no certified descent and ascent above ({px:g}, {py:g})")
        knife = np.vstack([np.array([[px, py, z] for z in np.arange(pr.hover_z - 1.0, low - 0.5, -1.0)]),
                           np.array([[px, py, z] for z in np.arange(low + 1.0, pr.hover_z + 0.5, 1.0)])])
        seq["right"].append(knife), seq["left"].append(np.repeat(pos["left"][None, :], len(knife), axis=0))
        bottoms.append((sum(len(x) for x in seq["right"]) - 1 - (len(knife) - 1 - int(np.argmin(knife[:, 2]))), assist))
        report.append({"point": [px, py], "lowest_z": float(low), "above_sponge_mm": float(low - cfg.task.sponge.top_z),
                       "assist": assist.tolist(), "assist_mm": float(np.linalg.norm(assist[:2] - (px, py)))})
    transfer(start)
    if pr.get("gripper_follows", True):
        # user 2026-11-19 (no arm waits for the other): the gripper never stands still for the knife; it glides from
        # one assist position to the next, arriving as the knife reaches the bottom of that probe, and from the last
        # one back to the start as the knife returns. plan.check certifies it like any plan.
        n_total = sum(len(x) for x in seq["right"])
        marks = [(0, start["left"], None)] + [(k, a, q["point"]) for (k, a), q in zip(bottoms, report)] \
            + [(n_total - 1, start["left"], None)]
        g = [start["left"][None, :]]
        for (k0, a0, _), (k1, a1, pt) in zip(marks[:-1], marks[1:]):
            pt = pt if pt is not None else report[-1]["point"]
            g.append(_glide(a0, a1, k1 - k0, pt))
        seq["left"] = g
    paths = {}
    for a in ARMS:
        p = np.vstack([s for s in seq[a] if len(s)])
        u = np.diff(p, axis=0) / dt
        if np.abs(u).max() > 20.0 + 1e-9:
            raise RuntimeError(f"probe: {a} needs {np.abs(u).max():.0f} mm/s per axis (> 20): lower transfer_speed")
        paths[a] = {"p": p, "u": u, "t": np.arange(len(p)) * dt}
    return paths, report


# ------------------------------------------------------------------ T3 dry: grasp (hold) and cut
def lowest_hold_z(cfg, ctrl, arm, xy, top_z, floor_z):
    """The lowest z (whole mm) above (x, y) where `arm` may HOLD still (certified zero input), reached by certified
    1 mm steps down from top_z and left by certified 1 mm steps back up. None if none."""
    down, up, zero = np.array([0.0, 0.0, -10.0]), np.array([0.0, 0.0, 10.0]), np.zeros(3)
    best, z = None, float(top_z)
    while z > floor_z and _certified(ctrl, cfg, arm, (xy[0], xy[1], z), down):
        low = z - 1.0
        if _certified(ctrl, cfg, arm, (xy[0], xy[1], low), zero) and all(
                _certified(ctrl, cfg, arm, (xy[0], xy[1], zz), up) for zz in np.arange(low, top_z, 1.0)):
            best = low
        z -= 1.0
    return best


def cut_depth(cfg, ctrl, a, b, hover_z, floor_z):
    """The lowest z for a straight knife cut from a to b (xy): certified way down at a, every 1 mm step along the
    line at that z, and the way back up at b."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = int(np.ceil(np.max(np.abs(b - a))))
    line = [np.round(a + (b - a) * k / n) for k in range(n + 1)]
    step = (b - a) / n * 10.0                                      # mm/s per axis (whole mm per 0.1 s)
    z = lowest_certified_z(cfg, ctrl, a, hover_z, floor_z)
    while z is not None and z < hover_z:
        ok = all(_certified(ctrl, cfg, "right", (p[0], p[1], z), np.r_[np.round(q - p) * 10.0, 0.0])
                 for p, q in zip(line[:-1], line[1:]))
        ok = ok and all(_certified(ctrl, cfg, "right", (line[-1][0], line[-1][1], zz), [0, 0, 10.0])
                        for zz in np.arange(z, hover_z, 1.0))
        if ok:
            return z, line
        z += 1.0
    return None, line


def cut_paths(cfg, task, controllers=None, dt=0.1):
    """T3 DRY (tasks.<task>, mode: cut): the gripper goes to its hold point at the sponge's edge and down to the
    lowest height where it may hold still (jaws stay closed: no grasp), the knife cuts a straight line through the
    sponge top at the lowest certified depth while the gripper holds, then both go up and return to the start.
    Every step moves except the gripper's certified hold."""
    ct = task.cut
    if controllers is None:
        from . import synthesis
        controllers = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ARMS}
    sp = cfg.task.sponge
    floor = float(sp.top_z) - float(sp.d_max)
    step = float(ct.transfer_speed) * dt
    start = {a: np.round(np.asarray(task[f"start_{a}"], float)) for a in ARMS}
    hold_xy = np.asarray(ct.hold_xy, float)
    hold_z = lowest_hold_z(cfg, controllers["left"], "left", hold_xy, float(ct.hold_approach_z), floor)
    if hold_z is None:
        raise RuntimeError(f"cut: no certified hold for the gripper above {hold_xy.tolist()}")
    depth, line = cut_depth(cfg, controllers["right"], ct.start_xy, ct.end_xy, float(ct.hover_z), floor)
    strokes = int(ct.get("strokes", 1))                     # T6: saw strokes along the same line (1 = one pass)
    if strokes > 1 and depth is not None:                   # the way back must be certified at the same depth
        back, _ = cut_depth(cfg, controllers["right"], ct.end_xy, ct.start_xy, float(ct.hover_z), floor)
        depth = None if back is None else max(depth, back)
    if depth is None:
        raise RuntimeError("cut: no certified cutting depth along the line")
    pos = dict(start)
    seq = {a: [start[a][None, :]] for a in ARMS}

    def both(r, l):
        n = max(len(r), len(l))
        for a, s in (("right", r), ("left", l)):
            if len(s) < n:                                     # the shorter one starts later (waits at its start)
                s = np.vstack([np.repeat(pos[a][None, :], n - len(s), axis=0), s]) if len(s) else np.repeat(pos[a][None, :], n, axis=0)
            seq[a].append(s)
            pos[a] = s[-1].copy()

    knife_hover = np.r_[line[0], ct.hover_z]
    hold_top = np.r_[hold_xy, ct.hold_approach_z]
    n = max(int(np.ceil(np.max(np.abs(knife_hover - pos["right"])) / step)), int(np.ceil(np.max(np.abs(hold_top - pos["left"])) / step)))
    both(_move(pos["right"], knife_hover, step, n), _move(pos["left"], hold_top, step, n))          # 1 transfer
    # 2-4 (user 2026-11-19: no arm waits for the other): both go down TOGETHER (the gripper is pressing before the
    # knife reaches the sponge top), the knife saws while the gripper holds the sponge (the hold IS the gripper's
    # task), then both come up TOGETHER (the gripper lets go once the knife is out of the sponge)
    top = float(sp.top_z)
    g_down = _move(pos["left"], np.r_[hold_xy, hold_z], 1.0)
    knife_down = _move(pos["right"], np.r_[line[0], depth], 1.0)
    touch = int(np.argmax(knife_down[:, 2] <= top)) if np.any(knife_down[:, 2] <= top) else len(knife_down)
    lag = max(0, len(g_down) - touch)                         # knife starts this many steps later (normally 0-3)
    fwd = np.array([np.r_[p, depth] for p in line])
    legs = [fwd[1:] if k % 2 == 0 else fwd[::-1][1:] for k in range(strokes)]
    cut = np.vstack(legs)
    knife_up = _move(cut[-1], np.r_[cut[-1][:2], ct.hover_z], 1.0)
    clear = int(np.argmax(knife_up[:, 2] > top)) + 1 if np.any(knife_up[:, 2] > top) else len(knife_up)
    g_up = _move(np.r_[hold_xy, hold_z], hold_top, 1.0)
    knife = np.vstack([np.repeat(pos["right"][None, :], lag, axis=0), knife_down, cut, knife_up])
    t_up = lag + len(knife_down) + len(cut) + clear           # gripper starts up once the knife is out
    grip = np.vstack([g_down, np.repeat(g_down[-1][None, :], t_up - len(g_down), axis=0), g_up])
    n = max(len(knife), len(grip))
    knife = np.vstack([knife, np.repeat(knife[-1][None, :], n - len(knife), axis=0)])
    grip = np.vstack([grip, np.repeat(grip[-1][None, :], n - len(grip), axis=0)])
    seq["right"].append(knife), seq["left"].append(grip)
    pos["right"], pos["left"] = knife[-1].copy(), grip[-1].copy()
    n = max(int(np.ceil(np.max(np.abs(start["right"] - pos["right"])) / step)), int(np.ceil(np.max(np.abs(start["left"] - pos["left"])) / step)))
    both(_move(pos["right"], start["right"], step, n), _move(pos["left"], start["left"], step, n))  # 5 return
    paths = {}
    for a in ARMS:
        p = np.vstack([s for s in seq[a] if len(s)])
        paths[a] = {"p": p, "u": np.diff(p, axis=0) / dt, "t": np.arange(len(p)) * dt}
    report = {"hold": np.r_[hold_xy, hold_z].tolist(), "hold_above_sponge_mm": float(hold_z - sp.top_z),
              "cut": [np.r_[line[0], depth].tolist(), np.r_[line[-1], depth].tolist()], "cut_depth_mm": float(sp.top_z - depth),
              "cut_length_mm": float(np.linalg.norm(np.asarray(line[-1]) - line[0])), "strokes": strokes,
              "gripper_to_cut_mm": float(min(np.linalg.norm(np.asarray(q) - hold_xy) for q in line))}
    return paths, report


# ------------------------------------------------------------------ side cuts (T3, T5-T8): bent wrists, jaws
def side_cut_paths(cfg, task, controllers=None, dt=0.1):
    """Side cut (tasks.<task>, mode side_cut; user 2026-11-19): both wrists held bent for the whole task
    (tasks.<task>.wrist -> arms.<arm>.held_wrist_deg): the knife blade lies FLAT, pointing +x, its sharp edge facing
    the front; the gripper's jaws open up / down. The knife comes down BEHIND the sponge (y_out) to the black / white
    boundary (cut_z) and slices toward the front: one entry per pass, {x: knife tip x (the blade lies to its left),
    y_in: how far, strokes: in-out repeats on the same line (saw)}.

    grip.when:
      hold  the gripper comes in (approach -> grip, jaws open), closes, holds while the knife slices, opens, backs out
      after the knife slices first and leaves (up, then aside to knife_park); then the gripper comes in to the cut
            layer, closes, follows grip.peel (waypoints, jaws closed: lifts the cut black layer), opens, backs out
    Returns (paths, report); paths[left]["jaw"] = jaw opening % per node."""
    sc = task.side_cut
    start = {a: np.round(np.asarray(task[f"start_{a}"], float)) for a in ARMS}
    step = float(sc.transfer_speed) * dt
    z, hz = float(sc.cut_z), float(sc.hover_z)
    passes = [dict(p) for p in sc.passes]
    g = sc.grip
    approach = np.asarray(g.approach, float)
    grip_pt = np.asarray(g.point, float)
    open_pct = float(g.open_pct)
    nclose = int(round(1.0 / dt))
    seq = {a: [start[a][None, :]] for a in ARMS}
    jaw = [0.0]
    pos = dict(start)

    def add(r, l, j):
        r, l = np.asarray(r, float).reshape(-1, 3), np.asarray(l, float).reshape(-1, 3)
        n = max(len(r), len(l))
        for a, sq in (("right", r), ("left", l)):
            last = sq[-1] if len(sq) else pos[a]
            sq = np.vstack([sq, np.repeat(last[None, :], n - len(sq), axis=0)]) if n > len(sq) else sq
            seq[a].append(sq)
            pos[a] = sq[-1].copy()
        j = list(j)
        jaw.extend(j + [j[-1] if j else jaw[-1]] * (n - len(j)))

    def transfer(a, to):
        return _move(pos[a], to, step)

    def knife_slices(p):
        out = []
        for i, ps in enumerate(passes):
            x, y_in = float(ps["x"]), float(ps["y_in"])
            if i:
                out.append(_move(p, np.r_[x, sc.y_out, z], 1.0))
                p = out[-1][-1]
            for _ in range(int(ps.get("strokes", 1))):
                inn = _move(p, np.r_[x, y_in, z], 1.0)
                back = _move(inn[-1], np.r_[x, sc.y_out, z], 1.0)
                out += [inn, back]
                p = back[-1]
        return np.vstack(out)

    def gripper_in():
        """down beside the sponge, in to the grip point, close (1 s): nodes, jaw %"""
        gd = _move(np.r_[approach[:2], hz], approach, 1.0)
        gi = _move(approach, grip_pt, 1.0)
        nodes = np.vstack([gd, gi, np.repeat(grip_pt[None, :], nclose, axis=0)])
        return nodes, [open_pct] * (len(gd) + len(gi)) + list(np.linspace(open_pct, 0.0, nclose))

    def gripper_out(frm):
        """open (1 s), back out to the approach point, up: nodes, jaw %"""
        go = _move(frm, np.r_[approach[:2], frm[2]], 1.0)
        gu = _move(go[-1] if len(go) else frm, np.r_[approach[:2], hz], 1.0)
        nodes = np.vstack([np.repeat(frm[None, :], nclose, axis=0), go, gu])
        return nodes, list(np.linspace(0.0, open_pct, nclose)) + [open_pct] * (len(go) + len(gu))

    k0 = np.array([float(passes[0]["x"]), sc.y_out, hz])
    press = np.asarray(g.press, float) if g.get("press") is not None else None    # peel: press down while slicing
    g_top = np.r_[(press if press is not None else approach)[:2], hz]
    if g.when == "hold_after":                                    # the gripper goes straight to its waiting point
        g_top = np.asarray(g.wait, float)
    # A: transfer both (the gripper opens its jaws on the way)
    tk, tg = transfer("right", k0), transfer("left", g_top)
    n = max(len(tk), len(tg))
    add(_move(pos["right"], k0, step, n), _move(pos["left"], g_top, step, n), np.linspace(0.0, open_pct, n))
    kd = _move(pos["right"], np.r_[k0[:2], z], 1.0)
    if g.when == "hold_after":
        # T7 (2026-11-23): with the gripper on the knife's LEFT (after the swap) the shafts lean toward each other and
        # meet whenever the knife passes level with the gripper. So the gripper waits behind the sponge (grip.wait)
        # while the knife enters the back edge; once the knife's tip is in front of grip.engage_y it comes down and
        # presses (grip.point, behind the knife's position from then on); the knife slices through and LEAVES AT
        # THE FRONT (up), never passing back; then the gripper lets go.
        ps = passes[0]
        x, y_in = float(ps["x"]), float(ps["y_in"])
        wait = np.asarray(g.wait, float)
        k_down = _move(pos["right"], np.r_[k0[:2], z], 1.0)
        k_cut = _move(k_down[-1], np.r_[x, y_in, z], 1.0)
        k_seq = np.vstack([k_down, k_cut])
        engage = int(np.argmax(k_seq[:, 1] <= float(g.engage_y)))
        g_to_wait = _move(pos["left"], wait, 1.0)
        legs, p = [], wait                                   # wait -> follow (grip.path waypoints) -> press (grip.point)
        for w in list(g.get("path", [])) + [grip_pt]:
            legs.append(_move(p, w, 1.0))
            p = np.asarray(w, float)
        g_down = np.vstack([q for q in legs if len(q)])
        n_wait = max(0, engage - len(g_to_wait))
        g_seq = np.vstack([g_to_wait, np.repeat(wait[None, :], n_wait, axis=0), g_down])
        n = max(len(k_seq), len(g_seq))
        add(k_seq, g_seq, [0.0] * n)                                     # B+C: enter, slice, the gripper presses
        k_up = _move(pos["right"], np.r_[pos["right"][:2], float(sc.get("knife_exit_z", hz))], 1.0)   # D: up at the front
        add(k_up, np.repeat(pos["left"][None, :], len(k_up), axis=0), [0.0] * len(k_up))
        g_up = _move(pos["left"], np.r_[pos["left"][:2], hz], 1.0)       # the gripper lets go
        add(np.empty((0, 3)), g_up, [0.0] * len(g_up))
    elif g.when == "hold":
        gn, gj = gripper_in()
        add(kd, gn, gj)                                                  # B: both down, the gripper grips
        kn = knife_slices(pos["right"])
        hold_pt = pos["left"].copy()
        rel_y = g.get("release_y")
        if g.get("regrip"):
            # T7 (user 2026-11-24: "the sponge needs support"): the gripper presses the FRONT of the sponge while the
            # knife cuts the back part, lets go and lifts away as the knife comes level, then presses AGAIN behind the
            # knife (regrip.point) and holds through the end of the cut. The shafts lean toward each other: level with
            # the knife in the cut the gripper is clear only near z 160, so the knife STOPS (blade in the sponge)
            # while the gripper climbs (grip.retreat) and while it comes down again (regrip.path); it cuts on in
            # between. The knife cuts forward ONCE and leaves upward at the front (returning through the cut would pass
            # the pressing gripper).
            rg = g.regrip
            ps = passes[0]
            x_k, y_in = float(ps["x"]), float(ps["y_in"])
            gstep = float(g.get("retreat_step", 1.0))

            def legs(frm, waypoints, first_step):
                out, q = [], np.asarray(frm, float)
                for i_w, w in enumerate(waypoints):  # the first leg (in / out of the sponge) at the sponge-zone 10 mm/s
                    out.append(_move(q, w, first_step if i_w == 0 else gstep))
                    q = np.asarray(w, float)
                return np.vstack([l for l in out if len(l)])

            def both(kseq, gseq):                      # side by side; the shorter one waits at its last node
                add(kseq, gseq, [0.0] * max(len(kseq), len(gseq)))

            both(_move(pos["right"], np.r_[x_k, float(rel_y), z], 1.0), np.empty((0, 3)))   # C1: cut, 1st press
            both(np.empty((0, 3)), legs(pos["left"], g.retreat, 1.0))                     # C2: knife stops, up
            both(_move(pos["right"], np.r_[x_k, float(rg.engage_y), z], 1.0),               # C3: cut on; the gripper
                 _move(pos["left"], rg.above, gstep))                                       #     moves over, high
            down = legs(pos["left"], list(rg.get("path", [])), gstep) if rg.get("path") else np.empty((0, 3))
            down = np.vstack([down, _move(down[-1] if len(down) else pos["left"], rg.point, 1.0)])   # into it: 10 mm/s
            both(np.empty((0, 3)), down)                                                    # C4: knife stops, down
            both(_move(pos["right"], np.r_[x_k, y_in, z], 1.0), np.empty((0, 3)))           # C5: cut to the front
            # D: the gripper lets go and climbs to a waiting point high over the sponge's right side (regrip.leave);
            # the knife goes home BACK THROUGH ITS OWN CUT at the cut height, then up behind the sponge
            # (side_cut.knife_return); then the gripper goes home (E below: nothing left). Lifting the knife at the
            # front, or the gripper waiting anywhere lower, puts the shafts across each other on the way back.
            both(np.empty((0, 3)), legs(pos["left"], list(rg.leave), 1.0))
            both(legs(pos["right"], list(sc.knife_return) + [start["right"]], 1.0), np.empty((0, 3)))
            both(np.empty((0, 3)), _move(pos["left"], start["left"], step))
        elif rel_y is None:
            gn = np.repeat(hold_pt[None, :], len(kn), axis=0)
        else:
            # the gripper presses while the knife cuts the back part, then lifts to lift_to_z while the knife finishes
            # (T7, 2026-11-23: with the gripper on the knife's side the shafts cross above the sponge, and meet when
            # the knife passes level with a pressing gripper; lifted, its shaft passes above the knife's)
            k_rel = int(np.argmax(kn[:, 1] <= float(rel_y))) if np.any(kn[:, 1] <= float(rel_y)) else len(kn)
            if g.get("retreat"):                     # T7: let go and back away along these waypoints (ahead of the knife)
                legs, q = [], hold_pt
                for i_w, w in enumerate(g.retreat):    # the first leg (out of the sponge) at the sponge-zone 10 mm/s
                    legs.append(_move(q, w, 1.0 if i_w == 0 else float(g.get("retreat_step", 1.0))))
                    q = np.asarray(w, float)
                up = np.vstack([l for l in legs if len(l)])
            else:
                up = _move(hold_pt, np.r_[hold_pt[:2], float(g.lift_to_z)], 1.0)
            gn = np.vstack([np.repeat(hold_pt[None, :], k_rel, axis=0), up])
            gn = gn[:len(kn)] if len(gn) >= len(kn) else np.vstack([gn, np.repeat(gn[-1][None, :], len(kn) - len(gn), axis=0)])
        if not g.get("regrip"):
            add(kn, gn, [0.0] * len(kn))                                 # C: slice; the gripper holds
            ku = _move(pos["right"], np.r_[pos["right"][:2], hz], 1.0)
            gn, gj = gripper_out(pos["left"].copy())
            add(ku, gn, gj)                                              # D: up / let go (lifted already: from there)
    else:                                                                # after: slice first, then grip and peel
        kn = np.vstack([kd, knife_slices(kd[-1])])
        if press is not None:                     # the gripper presses the sponge down (jaws closed) while the knife slices
            gp = _move(pos["left"], press, 1.0)
            add(kn, gp, [0.0] * max(len(kn), len(gp)))
        else:
            add(kn, np.repeat(pos["left"][None, :], len(kn), axis=0), [open_pct] * len(kn))
        park = np.asarray(sc.knife_park, float)
        kx = _move(pos["right"], np.r_[park[0], sc.y_out, z], 1.0)   # first away from the gripper, low behind the sponge
        ku = np.vstack([kx, _move(kx[-1] if len(kx) else pos["right"], np.r_[park[0], sc.y_out, hz], 1.0)])
        kp = _move(ku[-1], park, step)
        if press is not None:                     # the gripper lifts off and goes over to the peel approach as the knife leaves
            gl = np.vstack([_move(pos["left"], np.r_[press[:2], hz], 1.0)])
            gl = np.vstack([gl, _move(gl[-1], g_top2 := np.r_[approach[:2], hz], step)])
            nk = len(ku) + len(kp)
            add(np.vstack([ku, kp]), gl, list(np.linspace(0.0, open_pct, max(nk, len(gl)))))
        else:
            add(np.vstack([ku, kp]), np.repeat(pos["left"][None, :], len(ku) + len(kp), axis=0), [open_pct] * (len(ku) + len(kp)))
        gn, gj = gripper_in()
        peel, p = [], grip_pt
        for w in g.get("peel", []):
            seg = _move(p, w, 1.0)
            peel.append(seg)
            p = seg[-1]
        peel = np.vstack(peel) if peel else np.empty((0, 3))
        go, gjo = gripper_out(np.asarray(p, float))
        gl = np.vstack([gn, peel, go])
        add(np.repeat(park[None, :], len(gl), axis=0), gl, gj + [0.0] * len(peel) + gjo)
    # E: both return (the jaws close on the way)
    n = max(len(transfer("right", start["right"])), len(transfer("left", start["left"])))
    if n:                                                                # (T7 regrip: both are home already)
        add(_move(pos["right"], start["right"], step, n), _move(pos["left"], start["left"], step, n),
            np.linspace(open_pct, 0.0, n))
    paths = {}
    for a in ARMS:
        pa = np.vstack([q for q in seq[a] if len(q)])
        paths[a] = {"p": pa, "u": np.diff(pa, axis=0) / dt, "t": np.arange(len(pa)) * dt}
    paths["left"]["jaw"] = np.asarray(jaw, float)
    sp = cfg.task.sponge
    report = {"cut_z": z, "below_top_mm": float(sp.top_z - z), "passes": passes,
              "slice_into_sponge_mm": [float(sp.center_xy[1] + sp.size_xy[1] / 2 - p["y_in"]) for p in passes],
              "grip": grip_pt.tolist(), "grip_when": g.when, "wrist_deg": {a: list(task.wrist[a]) for a in ARMS}}
    return paths, report

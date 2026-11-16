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
        report.append({"point": [px, py], "lowest_z": float(low), "above_sponge_mm": float(low - cfg.task.sponge.top_z),
                       "assist": assist.tolist(), "assist_mm": float(np.linalg.norm(assist[:2] - (px, py)))})
    transfer(start)
    paths = {}
    for a in ARMS:
        p = np.vstack([s for s in seq[a] if len(s)])
        u = np.diff(p, axis=0) / dt
        if np.abs(u).max() > 20.0 + 1e-9:
            raise RuntimeError(f"probe: {a} needs {np.abs(u).max():.0f} mm/s per axis (> 20): lower transfer_speed")
        paths[a] = {"p": p, "u": u, "t": np.arange(len(p)) * dt}
    return paths, report

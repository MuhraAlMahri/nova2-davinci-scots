"""
T11 (user 2026-11-30): the planner picks the gripper arm's LEAN for a cutting task, once, before the cut.

The arm and the instrument are redundant for a tip position: the tip can press the same spot with the shaft leaning in
many directions (arms.<arm>.tool_tilt_deg rotates the held tool orientation). Which lean is used decides how long the
gripper's shaft stays clear of the knife's while the knife cuts. A task asks for the search with

    tool_tilt: {left: auto}          (lean_from: <the leg with the cut>, for a sequence)

choose() tries every reachable lean (rx, ry in -45..45 deg, 5 deg steps, wrist as held) with the tip at the task's
press point and returns the one whose shaft and instrument stay clear of the knife for the longest stretch of the cut
from its start (the planner's margins: tools.threshold + coop tip_buffer, shaft_min_distance + coop shaft_buffer);
ties: the larger smallest margin on that stretch, then the lean nearest today's. The lean is then FIXED for the whole
run: the safety controllers, the plan and the runtime all use it like any other tool tilt (no runtime change).
"""

import copy
import hashlib
import itertools
import json

import numpy as np

from .config import ROOT

CACHE = ROOT / "results" / "cache" / "lean"
STEP_DEG, MAX_DEG, SAMPLE_MM = 5, 45, 5.0
VERIFY = 10                       # best leans checked against a synthesized safety controller (about 40 s each, once)


def choose(cfg, task_name, arm="left", log=None):
    """[rx, ry, 0] deg for `arm` in task `task_name` (cfg: already holding the task's wrists), and a short report."""
    task = cfg.tasks[task_name]
    work = cfg.tasks[task.get("lean_from") or task_name]
    sc, co = work.side_cut, dict(cfg.get("coop_defaults") or {}, **dict(work.get("coop") or {}))
    key = hashlib.sha1(json.dumps([cfg["arms"], cfg["instrument"], cfg["robots"], dict(cfg["monitors"]), dict(sc), co,
                                   [work[f"start_{arm}"], work[f"goal_{arm}"], task[f"start_{arm}"], task[f"goal_{arm}"]],
                                   STEP_DEG, MAX_DEG, "certified-v2"],
                                  sort_keys=True, default=str).encode()).hexdigest()[:16]
    path = CACHE / f"{arm}_{key}.json"
    if path.exists():
        out = json.loads(path.read_text())
        return out["tilt"], out
    from . import geometry, monitors as mon, tools
    from .arm import Arm
    other = "right" if arm == "left" else "left"
    K, bK, bG = Arm(cfg, other), geometry.base_pose(cfg, other)[:3, 3], geometry.base_pose(cfg, arm)[:3, 3]
    kx, z = float(sc.passes[0]["x"]), float(sc.cut_z)
    y0, y1 = float(sc.y_out), float(sc.passes[0]["y_in"])
    n = max(1, int(round(abs(y1 - y0) / SAMPLE_MM)))
    ys = [y0 + (y1 - y0) * i / n for i in range(n + 1)]
    kshafts = []
    for y in ys:
        q = K.ik(np.array([kx, y, z]) - bK, K.q_start)
        t, h = K.shaft(q)
        kshafts.append((t + bK, h + bK))
    P = np.asarray(sc.grip.point, float)
    must_reach = [P, P + [0.0, 0.0, float(sc.hover_z) - P[2]], np.asarray(work[f"start_{arm}"], float),
                  np.asarray(work[f"goal_{arm}"], float), np.asarray(task[f"start_{arm}"], float),
                  np.asarray(task[f"goal_{arm}"], float)]
    need_tool = tools.threshold(cfg) + float(co["tip_buffer"])
    need_shaft = float(cfg.monitors.shaft_min_distance) + float(co["shaft_buffer"])
    now = [float(v) for v in cfg.arms[arm].tool_tilt_deg]
    rows = []
    for rx, ry in itertools.product(range(-MAX_DEG, MAX_DEG + 1, STEP_DEG), repeat=2):
        c = copy.deepcopy(cfg)
        c.arms[arm]["tool_tilt_deg"] = [float(rx), float(ry), 0.0]
        G = Arm(c, arm)
        qs = [G.ik(x - bG, G.q_start) for x in must_reach]
        if any(q is None or not G.singularity_ok(q) for q in qs):
            continue
        t, h = G.shaft(qs[0])
        S = (t + bG, h + bG)
        margins = []
        for y, ks in zip(ys, kshafts):
            pr, pl = ([kx, y, z], P) if other == "right" else (P, [kx, y, z])
            sh = (ks, S) if other == "right" else (S, ks)
            margins.append(min(tools.gap(c, pr, pl) - need_tool, mon.shafts(sh[0], sh[1], c).value - need_shaft))
        clear = next((i for i, m in enumerate(margins) if m < 0.0), len(margins))
        stretch = abs(ys[max(clear - 1, 0)] - y0) if clear else -1.0
        rows.append((stretch, min(margins[:clear]) if clear else -1e9, -float(np.hypot(rx - now[0], ry - now[1])), rx, ry))
    if not rows:
        raise RuntimeError(f"lean: no reachable lean of the {arm} arm for task {task_name}")
    rows.sort(reverse=True)
    # reachable is not enough: the arm's SAFETY CONTROLLER for that lean must certify standing at every one of these
    # points (the lean changes the unreachable zones it keeps out of). Checked best first; today's lean always passes.
    from . import synthesis
    best, tried = None, 0
    for row in rows[:VERIFY]:
        c = copy.deepcopy(cfg)
        c.arms[arm]["tool_tilt_deg"] = [float(row[3]), float(row[4]), 0.0]
        ctrl = synthesis.load_or_synthesize(c, arm, log=lambda *a: None)[0]
        tried += 1
        ok = True
        for x in must_reach:
            safe = ctrl.safe_inputs(np.asarray(x, float) - bG)
            ok = ok and bool(len(safe)) and bool(np.any(np.all(np.abs(safe) < 1e-9, axis=1)))
        if ok:
            best = row
            break
    if best is None:
        best = next((r for r in rows if [r[3], r[4]] == [int(now[0]), int(now[1])]), rows[0])
    cur = next((r for r in rows if [r[3], r[4]] == [int(now[0]), int(now[1])]), None)
    out = {"tilt": [float(best[3]), float(best[4]), 0.0], "holds_mm": round(best[0], 1), "leans_tried": len(rows),
           "today_tilt": now, "today_holds_mm": None if cur is None else round(cur[0], 1),
           "cut_mm": round(abs(y1 - y0), 1), "press_point": P.tolist(), "controllers_checked": tried,
           "ranking": [[r[3], r[4], round(r[0], 1)] for r in rows[:VERIFY]]}
    CACHE.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, indent=1))
    if log:
        log(f"  lean: {arm} arm tilt {out['tilt'][:2]} keeps its shaft clear for the first {out['holds_mm']:g} of "
            f"{out['cut_mm']:g} mm of the cut (today's {now[:2]}: {out['today_holds_mm']} mm; {len(rows)} leans tried)")
    return out["tilt"], out

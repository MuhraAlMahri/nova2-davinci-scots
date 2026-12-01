"""
Reach margin of a two-arm plan, and a search for swap targets with enough of it.

    m = reach_margin(cfg, plan, synth)      # synth(cfg) -> {arm: safety controller}
    m -> {"max_lift_mm", "lift_step_mm", "reach_keepout_mm": {arm: mm}, "joints": {arm: {...}}}

max_lift_mm: the highest lift (in steps of LIFT_STEP up to LIFT_MAX) at which the same plan, shifted up, still passes
the full plan check with controllers for the raised workspace: what --first-run can use. reach_keepout_mm: the
smallest distance of the planned tips to the reach keep-outs (the regions without a singularity-safe IK).
joints: the smallest |J3| and J5 distance to their singular values, and the worst Jacobian condition number, along
the plan, with their limits (cfg.reach).

    cands = propose(cfg, base_y=None, log=print)            # shifted swap patterns, ranked by reach margin
"""

import copy
import hashlib
import json

import numpy as np

from .config import ROOT
from .geometry import arm_offset, build_arm_world
from .plan import ARMS, check, plan_hash, plan_task
from .vendor import kinematics as kin

LIFT_STEP = 10.0
LIFT_MAX = 80.0
CACHE = ROOT / "results" / "cache" / "reach_margin"


def max_lift(cfg, plan, synth, step=LIFT_STEP, top=LIFT_MAX):
    """Highest lift (multiples of step) at which the shifted plan passes every check; 0 if not even `step`."""
    from .firstrun import first_run_config, first_run_plan
    best = 0.0
    lift = step
    while lift <= top + 1e-9:
        c = copy.deepcopy(cfg)
        c.safety.first_run.lift_mm = lift
        cfg_fr = first_run_config(c, lift)
        try:
            first_run_plan(cfg, cfg_fr, plan, synth(cfg_fr))
        except RuntimeError:
            break                                              # the first lift that fails ends the search
        best = lift
        lift += step
    return best


def joint_margins(cfg, plan):
    r = cfg.reach
    out = {}
    for a in ARMS:
        q = np.asarray(plan[f"q_{a}"], float)
        j5 = np.abs((q[:, 4] + 90.0) % 180.0 - 90.0)
        cond = max(kin.conditioning(qq) for qq in q[::5])
        out[a] = {"min_abs_J3_deg": round(float(np.min(np.abs(q[:, 2]))), 1), "J3_limit_deg": r.j3_min,
                  "min_J5_from_singular_deg": round(float(j5.min()), 1), "J5_limit_deg": r.j5_min,
                  "max_condition": round(float(cond), 1), "condition_limit": r.cond_max}
    return out


def reach_keepout_distance(cfg, plan):
    out = {}
    for a in ARMS:
        boxes = [b for b in build_arm_world(cfg, a).keepouts if b.name.startswith("reach")]
        ref = np.asarray(plan[a], float) + arm_offset(cfg, a)
        out[a] = round(float(min((b.distance(ref).min() for b in boxes), default=np.inf)), 1)
    return out


def reach_margin(cfg, plan, synth, task="swap", compute=True):
    """Cached by the plan's hash (the margin depends only on the plan and the config). compute=False: only the cached
    value, None when there is none (the lift search re-plans at up to 8 heights: minutes, not for a real-arm run)."""
    key = plan_hash(cfg, task) + hashlib.sha1(json.dumps(np.asarray(plan["right"]).round(3).tolist()
                                                         + np.asarray(plan["left"]).round(3).tolist()).encode()).hexdigest()[:8]
    path = CACHE / f"{key}.json"
    if path.exists():
        return json.loads(path.read_text())
    if not compute:
        return None
    m = {"max_lift_mm": max_lift(cfg, plan, synth), "lift_step_mm": LIFT_STEP, "lift_searched_to_mm": LIFT_MAX,
         "reach_keepout_mm": reach_keepout_distance(cfg, plan), "joints": joint_margins(cfg, plan)}
    CACHE.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(m))
    return m


# ------------------------------------------------------------------ proposing targets
def shifted(cfg, dx, dy, base_y=None, dz=0.0, tilt=0.0):
    """The swap pattern (both starts and goals, and the planning band) moved by (dx, dy, dz); band clipped to the
    workspace. dz < 0 lowers the swap (the band's z stays: it must stay above the slow zone)."""
    c = copy.deepcopy(cfg)
    if base_y is not None:
        c.robots.right_base_xy = [c.robots.right_base_xy[0], float(base_y)]
    if tilt:                                                       # mirrored arms: opposite tilts about the flange y
        c.arms.right.tool_tilt_deg = [0.0, -float(tilt), 0.0]
        c.arms.left.tool_tilt_deg = [0.0, float(tilt), 0.0]
    sw = c.tasks.swap
    for a in ARMS:
        for k in ("start", "goal"):
            sw[f"{k}_{a}"] = list(np.add(sw[f"{k}_{a}"], [dx, dy, dz]))
    ws = c.task.workspace
    pts = np.array([sw[f"{k}_{a}"] for a in ARMS for k in ("start", "goal")], float)
    lo_x = min(ws.x[0], float(pts[:, 0].min()) - 30.0)             # the workspace follows the targets (>= 30 mm room)
    hi_x = max(ws.x[1], float(pts[:, 0].max()) + 30.0)
    f = c.task.frame
    lo_x, hi_x = max(lo_x, f.origin_xy[0]), min(hi_x, f.origin_xy[0] + f.outer_xy[0])      # but stays over the frame
    ws.x = [lo_x, hi_x]
    bx, by = sw.plan.band_xy.x, sw.plan.band_xy.y
    sw.plan.band_xy = {"x": [max(ws.x[0], bx[0] + dx), min(ws.x[1], bx[1] + dx)],
                       "y": [max(ws.y[0], by[0] + dy), min(ws.y[1], by[1] + dy)]}
    return c


def evaluate(cfg, synth, log=print):
    """Plan + check + reach margin for one configuration (never touches the plan cache). None if no safe plan."""
    ctrls = synth(cfg)
    try:
        paths, _ = plan_task(cfg, "swap", "auto", log=lambda *a: None)
    except RuntimeError as e:
        return {"ok": False, "why": str(e)[:120]}
    checks, t, ref, joints = check(cfg, paths, ctrls)
    if not checks["ok"]:
        return {"ok": False, "why": "plan check failed"}
    plan = {"t": t, "right": ref["right"], "left": ref["left"], "q_right": joints["right"], "q_left": joints["left"],
            "right_nodes": paths["right"]["p"], "left_nodes": paths["left"]["p"],
            "right_node_t": paths["right"]["t"], "left_node_t": paths["left"]["t"], "report": {"checks": checks},
            "source": "proposal"}
    m = reach_margin(cfg, plan, synth)
    return {"ok": True, "duration_s": checks["duration_s"], "tips_mm": round(checks["min_tip_separation"], 1),
            "shafts_mm": round(checks["min_shaft_distance"], 1), "keepouts_mm": round(checks["min_keepout_margin"], 1),
            "margin": m}


def propose(cfg, synth, base_y=None, offsets=None, log=print, tilts=(0.0,)):
    offsets = offsets or [(dx, dy, dz) for dz in (0.0, -10.0) for dy in (0.0, -20.0)
                          for dx in (0.0, -20.0, -40.0, -60.0)]
    out = []
    for tilt, (dx, dy, dz) in [(t, o) for t in tilts for o in offsets]:
        c = shifted(cfg, dx, dy, base_y, dz, tilt)
        if min(c.tasks.swap[f"{k}_{a}"][2] for a in ARMS for k in ("start", "goal")) < c.tasks.swap.plan.band_z[0]:
            continue                                           # below the planning band (the slow zone is beneath it)
        r = evaluate(c, synth, log)
        r.update(tilt=tilt, dx=dx, dy=dy, dz=dz, workspace_x=list(c.task.workspace.x), starts={a: c.tasks.swap[f"start_{a}"] for a in ARMS},
                 goals={a: c.tasks.swap[f"goal_{a}"] for a in ARMS}, band=dict(c.tasks.swap.plan.band_xy))
        log(f"  tilt {tilt:g} deg, offset ({dx:+.0f}, {dy:+.0f}, {dz:+.0f}) mm: " + (f"max lift +{r['margin']['max_lift_mm']:g} mm, tips {r['tips_mm']}, "
            f"shafts {r['shafts_mm']}, reach keep-outs {r['margin']['reach_keepout_mm']}" if r["ok"] else f"no plan ({r['why']})"))
        out.append(r)
    ok = [r for r in out if r["ok"]]
    ok.sort(key=lambda r: (-r["margin"]["max_lift_mm"], abs(r["dx"]) + abs(r["dy"]) + abs(r["dz"])))
    return ok, out

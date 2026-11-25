"""
Cautious first real-arm run (scripts/run_sim.py --first-run): the SAME checked swap, shifted up by safety.first_run.lift_mm
(50 mm) and streamed under half the tip-speed cap (safety.first_run.speed_cap, 5 mm/s).

    cfg_fr, ctrls_fr, plan_fr = best_first_run(cfg, plan, synth)   # the highest lift <= lift_mm that passes everything

    first_run_config(cfg, lift)       # workspace and planning band raised by `lift`, tip-speed cap halved
    first_run_plan(cfg, cfg_fr, plan, ctrls_fr)   # the normal plan + lift, RE-CHECKED with cfg_fr and its controllers

The shifted plan must pass the full plan check again (tip separation, shafts vs each other, the pole and the camera,
keep-out margins, IK and joint limits along the path, every planned input certified by the raised controllers at every
0.1 s sub-step). If the full lift fails (e.g. the raised path reaches the arm's reach limit), best_first_run steps it
down 10 mm at a time and uses the highest lift that passes (reported); if none passes, nothing is streamed.
"""

import copy

import numpy as np

from .plan import ARMS, check


def first_run_config(cfg, lift=None):
    fr = cfg.safety.first_run
    lift = float(fr.lift_mm if lift is None else lift)
    c = copy.deepcopy(cfg)
    c.task.workspace.z = [c.task.workspace.z[0], c.task.workspace.z[1] + lift + 10.0]   # room above the raised band
    for a in ARMS:
        c.tasks.swap[f"start_{a}"] = list(np.add(c.tasks.swap[f"start_{a}"], [0.0, 0.0, lift]))
        c.tasks.swap[f"goal_{a}"] = list(np.add(c.tasks.swap[f"goal_{a}"], [0.0, 0.0, lift]))
    c.tasks.swap.plan.band_z = [c.tasks.swap.plan.band_z[0] + lift, c.tasks.swap.plan.band_z[1] + lift]
    c.safety.hardware_speed_cap = float(fr.speed_cap)
    c.first_run_active = {"lift_mm": lift, "speed_cap": float(fr.speed_cap)}
    return c


def first_run_plan(cfg, cfg_fr, plan, controllers_fr):
    """The normal plan's nodes + lift (a collaborative plan: planned again from the raised starts to the raised goals),
    checked again under the first-run config and controllers. Raises when it fails any check."""
    lift = np.array([0.0, 0.0, float(cfg_fr.first_run_active["lift_mm"])])
    paths = {}
    rep = plan["report"]
    if rep.get("coop") and rep.get("task"):
        # collaborative plan: the same joint game PLANNED AGAIN from the raised starts to the raised goals with the
        # first-run controllers (a shifted copy is not certified by them everywhere)
        from .coop import coop_paths
        paths, coop_rep = coop_paths(cfg_fr, cfg_fr.tasks[rep["task"]], log=lambda *x: None, controllers=controllers_fr)
        rep = dict(rep, coop=coop_rep)
    else:
        for a in ARMS:
            p = np.asarray(plan[f"{a}_nodes"], float)[:, :3] + lift
            t = np.asarray(plan[f"{a}_node_t"], float)
            u = np.diff(p, axis=0) / np.diff(t)[:, None]
            paths[a] = {"p": p, "t": t, "u": np.round(u, 6)}
    checks, t, ref, joints = check(cfg_fr, paths, controllers_fr)
    if not checks["ok"]:
        raise RuntimeError(f"the +{lift[2]:g} mm first-run plan fails its checks: {checks}")
    report = dict(rep, checks=checks, first_run=cfg_fr.first_run_active)
    return {"t": t, "right": ref["right"], "left": ref["left"], "q_right": joints["right"], "q_left": joints["left"],
            "right_nodes": paths["right"]["p"], "left_nodes": paths["left"]["p"],
            "right_node_t": paths["right"]["t"], "left_node_t": paths["left"]["t"],
            "report": report, "source": f"{plan['source']} + {lift[2]:g} mm, re-checked"}


def best_first_run(cfg, plan, synthesize, log=print, step=10.0):
    """The highest lift <= safety.first_run.lift_mm (in `step` mm steps) whose shifted plan passes every check with
    its own controllers. synthesize(cfg_fr) -> controllers. Returns (cfg_fr, controllers_fr, plan_fr); raises if no
    lift passes (not even `step` mm)."""
    want = float(cfg.safety.first_run.lift_mm)
    floor = 0.0 if cfg.safety.first_run.get("allow_zero_lift") else step       # 0 = the plan at its own height
    tried = []
    lift = want
    while lift >= floor - 1e-9:
        cfg_fr = first_run_config(cfg, lift)
        ctrls = synthesize(cfg_fr)
        try:
            plan_fr = first_run_plan(cfg, cfg_fr, plan, ctrls)
        except RuntimeError as e:
            text = str(e)
            ch = text[text.find("{"):]
            tried.append(f"+{lift:g} mm fails ({_short(ch)})")
            log(f"  +{lift:g} mm: fails its checks ({_short(ch)})")
            lift -= step
            continue
        if lift < want:
            log(f"  using +{lift:g} mm, the highest lift that passes every check (asked: +{want:g} mm)"
                + (": the checked plan at its own height (safety.first_run.allow_zero_lift)" if lift == 0 else ""))
        plan_fr["report"]["first_run_tried"] = tried
        return cfg_fr, ctrls, plan_fr
    raise RuntimeError("no lift passes the checks: " + "; ".join(tried))


def _short(text):
    import re
    keys = {"min_keepout_margin": "keep-out margin", "uncertified_substeps": "uncertified sub-steps",
            "min_tip_separation": "tips", "min_shaft_distance": "shafts", "ik_failures": "IK failures"}
    out = []
    for k, name in keys.items():
        m = re.search(rf"'{k}': ([-0-9.e]+)", text)
        if m:
            out.append(f"{name} {float(m.group(1)):.1f}")
    return ", ".join(out)

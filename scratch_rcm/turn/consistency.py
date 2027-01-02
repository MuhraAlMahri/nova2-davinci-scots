"""The six tasks side by side: ports, limits, planner settings, speeds, the real-arm path (2026-12-31)."""
import json
import numpy as np
from nova2scots import config
TASKS = ["rope_cut", "tube_cut", "margin_excision", "wax_layers", "scoring", "tube_cut_free_end"]


def g(d, path, default="-"):
    for k in path.split("."):
        if d is None:
            return default
        try:
            d = d[k] if not hasattr(d, "get") else d.get(k, None)
        except Exception:
            return default
    return default if d is None else d


def plain(v):
    if hasattr(v, "items"):
        return {k: plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [plain(x) for x in v]
    if isinstance(v, float):
        return round(v, 2)
    return v


rows = {}
for t in TASKS:
    setup = config.load_setup(f"scratch_rcm/joint/params_{t}_joint.yaml")
    task = setup.tasks[t]
    c = config.for_task(setup, t)
    r = {}
    for a in ("right", "left"):
        r[f"port_{a}"] = plain(g(c, f"rcm.arms.{a}.port"))
        r[f"blade_{a}"] = "yes" if g(c, f"rcm.arms.{a}.blade") != "-" else "-"
        r[f"held_wrist_{a}"] = plain(g(c, f"arms.{a}.held_wrist_deg"))
    r["tool_tip_error"] = plain(g(task, "tool_tip_error"))
    for k in ("tool_separation_R", "shaft_min_distance", "obstacle_min_distance", "tip_separation"):
        r["mon." + k] = plain(g(c, "monitors." + k))
    co = g(task, "coop", {}) or {}
    r["coop"] = plain(dict(co)) if hasattr(co, "items") else co
    r["coop_defaults_keys"] = sorted((g(c, "coop_defaults", {}) or {}).keys())[:0]
    r["plan"] = plain(g(task, "plan"))
    r["execute"] = plain(g(task, "execute"))
    r["goal_tolerance"] = plain(g(task, "goal_tolerance"))
    r["goto_via"] = plain(g(c, "goto_via"))
    r["goto_lift_mm"] = plain(g(c, "goto_lift_mm"))
    r["hardware_speed_cap"] = plain(g(c, "safety.hardware_speed_cap"))
    r["joint_limits"] = "yes" if g(c, "joint_limits") != "-" else "-"
    r["self_housing_z"] = plain(g(c, "joint_limits.self_housing_z"))
    r["turn"] = "yes" if g(task, "turn") != "-" else "-"
    r["instrument.housing.z"] = plain(g(c, "instrument.housing.z"))
    r["model.w_max"] = plain(g(c, "model.w_max"))
    r["eta"] = plain(g(c, "abstraction.eta") if g(c, "abstraction.eta") != "-" else g(c, "grid.eta"))
    rows[t] = r
keys = list(rows[TASKS[0]].keys())
for k in keys:
    vals = [json.dumps(rows[t].get(k), default=str) for t in TASKS]
    same = len(set(vals)) == 1
    print(("SAME " if same else "DIFF ") + k)
    if not same:
        for t, v in zip(TASKS, vals):
            print(f"     {t:18s} {v[:230]}")
    else:
        print(f"     all: {vals[0][:230]}")

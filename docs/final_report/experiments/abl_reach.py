"""Planner ablation: moves from the reach controller (target in the specification) vs from the safety controller only."""
import sys, json, copy, time, numpy as np
sys.path.insert(0, ".")
from nova2scots import config, synthesis, coop, plan as planning
rows = []
for name in ("swap", "probe", "t5", "t11_work"):
    cfg = config.for_task(config.load(), name)
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, log=lambda *a, **k: None)[0] for a in ("right", "left")}
    for reach in (True, False):
        task = copy.deepcopy(cfg.tasks[name]); task["coop"] = dict(task.get("coop") or {}, reach=reach)
        t0 = time.time()
        try:
            paths, rep = coop.coop_paths(cfg, task, log=lambda *a, **k: None, controllers=ctrls)
            checks, t, ref, joints = planning.check(cfg, paths, ctrls)
            L = sum(float(np.linalg.norm(np.diff(np.asarray(paths[a]["p"]), axis=0), axis=1).sum()) for a in ("right", "left"))
            row = dict(task=name, reach=reach, ok=bool(checks["ok"]), plan_s=round(time.time() - t0, 1), duration=checks["duration_s"], tips=checks["min_tip_separation"],
                       shafts=checks["min_shaft_distance"], keepout=checks["min_keepout_margin"], path_mm=round(L), ranking=rep.get("ranking"), stats=rep.get("reach"),
                       elections=len([e for e in rep["events"] if e["event"] in ("elect", "flip")]), cut_ends=[e.get("uncut_mm") for e in rep["events"] if e["event"] == "cut_ends"])
        except Exception as e:
            row = dict(task=name, reach=reach, ok=False, plan_s=round(time.time() - t0, 1), error=str(e)[:200])
        rows.append(row); print(row, flush=True)
json.dump(rows, open(sys.argv[1], "w"), indent=1, default=float)

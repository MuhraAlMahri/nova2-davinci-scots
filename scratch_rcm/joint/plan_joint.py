import copy, sys, time, numpy as np
from nova2scots import config, synthesis, coop, tools
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks[task])
t["coop"] = dict(t.get("coop") or {}, pairs="joint", field_strides=[0])
t0 = time.time()
try:
    paths, rep = coop.coop_paths(cfg, t, log=print, controllers=ctrls)
except Exception as e:
    print("FAIL", str(e)[:600]); sys.exit(1)
P = {a: paths[a]["p"] for a in ("right", "left")}
g = min(tools.gap(cfg, P["right"][i], P["left"][i]) for i in range(0, len(P["right"]), 2))
print("plan s", rep["duration_s"], "wall", round(time.time()-t0,1), "min tool gap", round(g,1), "threshold", round(tools.threshold(cfg),1))
print("joint", rep.get("joint")); print("events", [e for e in rep["events"]][:20]); print("wax", rep.get("wax_solid"))
np.savez(f"scratch_rcm/joint/paths_{task}.npz", **{f"{a}_{k}": v for a in paths for k, v in paths[a].items()})

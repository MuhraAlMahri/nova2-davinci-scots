"""Plan tube_cut without the gripper's side corners (grasp.hop.corners false); print where it gets stuck."""
import copy, sys, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.tube_cut)
t.grasp.hop["corners"] = False
for k, v in (a.split("=") for a in sys.argv[1:]):
    t["coop"] = dict(t.coop, **{k: float(v) if v.replace(".", "").isdigit() else v})
r, _ = routes.build_routes(cfg, t, ctrls)
print("gripper points", len(r["left"][1]))
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try:
    paths, rep = P.plan()
    print("OK", rep["duration_s"], [e for e in rep["events"] if e["event"] in ("elect", "flip")][:6])
except Exception as e:
    print("FAILED", str(e)[:400])
    for e in P.events[-8:]:
        print("  EV", e)
print("gripper wp", P.R["left"].i, P.R["left"].wp.p if not P.R["left"].done else None,
      "knife wp", P.R["right"].i, P.R["right"].wp.p if not P.R["right"].done else None)

import numpy as np, copy
from nova2scots import config, synthesis, coop
from nova2scots.routes import build_routes
cfg = config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"); cfg.tasks["tube_cut"]["tool_tip_error"] = 5.5
cfg = config.for_task(cfg, "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks["tube_cut"]); routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None)
for a in ("right", "left"):
    for w in P.R[a].wps:
        s_, w_ = P.chains.obstacle_gap(a, w.p)
        print(a, np.round(w.p, 1).tolist(), "wrist+shaft to block/tube %.1f mm" % w_[0])

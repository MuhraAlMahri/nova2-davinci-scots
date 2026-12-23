import copy, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.tube_cut)
import os
if os.environ.get("AT10"):
    t.coop.u_max = 10.0; t.coop.speed_3d_max = 10.0
    for k in ("step",):
        pass
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try: P.plan()
except Exception as e: print("stop", str(e)[:150])
for tt, pos, roles, tg, mt, ms in P.trace[-700::25]:
    print(tt, "knife", np.round(pos["right"], 2).tolist(), "->", np.round(tg["right"]).tolist(), "| grip", np.round(pos["left"],1).tolist(), "->", np.round(tg["left"]).tolist(), round(mt,1), round(ms,1), roles)
for a in ("right", "left"):
    R = P.R[a]; print(a, "wp", R.i, np.round(R.wp.p).tolist(), "contact", R.wp.contact, "seg_from", R.seg_from, "after", R.wp.after, "mark", R.wp.mark, "sync", R.wp.sync)
print("events", P.events[-8:])

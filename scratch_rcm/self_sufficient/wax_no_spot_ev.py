import copy, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.wax_layers)
t["coop"] = dict(t.coop, max_s=60)
r, _ = routes.build_routes(cfg, t, ctrls)
for a in r:
    for wp in r[a][1]: wp.wait_clear = False
for a in r:
    print(a, [(i, np.round(w.p).tolist(), w.mark, w.after, w.contact) for i, w in enumerate(r[a][1][:8])])
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try: P.plan()
except Exception as e: print("FAILED", str(e)[:200])
for e in P.events:
    if 25 <= e["t"] <= 50: print(e)
for i in range(len(P.trace)):
    tt, pos, roles, tg, mt, ms = P.trace[i]
    if 41.8 <= tt <= 43.6: print(tt, np.round(pos["right"],1).tolist(), np.round(pos["left"],1).tolist(), mt, ms, roles)
print("wp idx", P.R["right"].i, P.R["left"].i)

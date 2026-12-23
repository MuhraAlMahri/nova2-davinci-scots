import copy, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.wax_layers); t["coop"] = dict(t.coop, max_s=15.3)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
om, op = P.margins, P.predicted_margin
def pm(p, tg, h):
    v = op(p, tg, h)
    if v < 0: print("predicted margin", round(v, 1), "nozzle", np.round(p["left"]).tolist(), "->", np.round(tg["left"]).tolist(), "knife", np.round(p["right"]).tolist(), "->", np.round(tg["right"]).tolist())
    return v
P.predicted_margin = pm
try: P.plan()
except Exception as e: print("stop", str(e)[:60])
print([e for e in P.events if 14 < e["t"] < 15.3])

import copy, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.wax_layers); t["coop"] = dict(t.coop, max_s=19.0)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
# record which ranking the planner uses: wrap candidates for the left arm
orig = P.candidates
info = {}
def cand(a, p, q, target, wp, **kw):
    out = orig(a, p, q, target, wp, **kw)
    if a == "left": info["last"] = (np.round(target).tolist(), getattr(wp, "straight", None) if wp is not None else "none", kw, len(out))
    return out
P.candidates = cand
try: P.plan()
except Exception as e: print("stop:", str(e)[:100])
for tt, pos, roles, tg, mt, ms in P.trace:
    if 14.8 <= tt <= 18.8 and abs(tt*10 % 2) < 1e-6:
        print(tt, "nozzle", np.round(pos["left"]).astype(int).tolist(), "target", np.round(tg["left"]).astype(int).tolist(),
              "knife", np.round(pos["right"]).astype(int).tolist(), "roles", roles, "m_tip", mt, "m_sh", ms)
print(P.events[-12:])

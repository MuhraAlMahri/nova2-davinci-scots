import copy, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.tube_cut)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
orig = P.candidates
seen = []
def cands(a, p, q, target, wp, hold_only=False, cap=None, no_reach=False):
    out = orig(a, p, q, target, wp, hold_only=hold_only, cap=cap, no_reach=no_reach)
    if True:
        seen.append((a, getattr(P, "_wide", None), hold_only, cap, None if wp is None else (wp.step, wp.straight, wp.contact), np.round(target, 1).tolist(), len(out), [x[0].tolist() for x in out[:6]]))
    return out
P.candidates = cands
try: P.plan()
except Exception as e: print("stop", str(e)[:150])
for s in seen[-8:]: print(s)
print("sup", P.sup)

"""Plan tube_cut; print the pair margins (tip, shaft) and the shaft monitor's worst pair while the knife is near AT."""
import numpy as np
from nova2scots import config, synthesis, coop, routes, monitors as mon
AT = np.array([294., 45, 93])
GT = np.array([286., 148, 85])
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
om = coop.CoopPlanner.margins
n = [0]
def marg(self, p, s):
    out = om(self, p, s)
    if np.linalg.norm(p["right"] - AT) < 0.6 and np.linalg.norm(p["left"] - GT) < 3.5 and n[0] < 12:
        n[0] += 1
        r = mon.shafts(s["right"], s["left"], self.cfg)
        print("M knife", p["right"], "grip", p["left"], "tip,shaft margins", np.round(out, 1), "shaft monitor", r.name if hasattr(r, "name") else "", round(r.value, 1), r.note, flush=True)
    return out
coop.CoopPlanner.margins = marg
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
r, _ = routes.build_routes(cfg, cfg.tasks.tube_cut, ctrls)
P = coop.CoopPlanner(cfg, cfg.tasks.tube_cut, ctrls, r, log=lambda *_: None)
try:
    P.plan()
except Exception as e:
    print("FAILED", str(e)[:200])

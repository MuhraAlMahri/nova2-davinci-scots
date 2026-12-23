"""Plan the wax with overrides (as plan_variant) and print both arms' candidate inputs once the knife stands at AT."""
import sys
import numpy as np
from nova2scots import config, synthesis, coop, routes
AT = np.array([313., 189, 110])
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")


oc = coop.CoopPlanner.candidates
n = [0]
def cands(self, a, p, q, target, wp, hold_only=False, cap=None):
    out = oc(self, a, p, q, target, wp, hold_only=hold_only, cap=cap)
    if np.linalg.norm(self.p_now["right"] - AT) < 0.6 if hasattr(self, "p_now") else (a == "right" and np.linalg.norm(p - AT) < 0.6):
        pass
    if a == "right" and np.linalg.norm(p - AT) < 0.6 and n[0] < 4:
        n[0] += 1
        print("KNIFE p", p, "target", target, "step", wp.step, "straight", wp.straight, "hold_only", hold_only, "cap", cap,
              "u_prev", self.u_prev[a], "cands", [x[0].tolist() for x in out], flush=True)
    if a == "left" and 0 < n[0] < 4:
        print("   NOZZLE p", p, "target", target, "cands", [x[0].tolist() for x in out][:12], flush=True)
    return out
coop.CoopPlanner.candidates = cands
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
r, _ = routes.build_routes(cfg, cfg.tasks.wax_layers, ctrls)
P = coop.CoopPlanner(cfg, cfg.tasks.wax_layers, ctrls, r, log=lambda *_: None)
try:
    P.plan()
except SystemExit:
    pass
except Exception as e:
    print("FAILED", str(e)[:200])

"""Plan tube_cut and print the gripper's candidates once it stands at AT."""
import numpy as np
from nova2scots import config, synthesis, coop, routes
AT = np.array([9999., 0, 0])
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
oc = coop.CoopPlanner.candidates
n = [0]
def cands(self, a, p, q, target, wp, hold_only=False, cap=None):
    out = oc(self, a, p, q, target, wp, hold_only=hold_only, cap=cap)
    if a == "left" and np.linalg.norm(p - AT) < 0.6 and n[0] < 4:
        n[0] += 1
        print("GRIP p", p, "target", target, "step", wp.step, "straight", wp.straight, "u_prev", self.u_prev[a],
              "cands", [x[0].tolist() for x in out], flush=True)
    return out
coop.CoopPlanner.candidates = cands
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
r, _ = routes.build_routes(cfg, cfg.tasks.wax_layers, ctrls)
P = coop.CoopPlanner(cfg, cfg.tasks.wax_layers, ctrls, r, log=lambda *_: None)
try:
    P.plan()
except Exception as e:
    print("FAILED", str(e)[:150])
for e in P.events[:40]:
    print("EV", {k: (np.round(v, 1).tolist() if isinstance(v, np.ndarray) else v) for k, v in e.items()})
tr = P.trace
for i in range(0, len(tr), 10):
    print(f"{i/10:5.1f} K {np.round(tr[i][1]['right'],0).tolist()} N {np.round(tr[i][1]['left'],0).tolist()}")

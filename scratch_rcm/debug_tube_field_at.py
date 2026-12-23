import copy, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.tube_cut); t["coop"] = dict(t.coop, field_stride=2)
oc = coop.CoopPlanner.candidates
n = [0]
def cands(self, a, p, q, target, wp, hold_only=False, cap=None):
    out = oc(self, a, p, q, target, wp, hold_only=hold_only, cap=cap)
    if a == "left" and self.p_now["right"][1] > 85 and self.p_now["right"][0] > 300 and n[0] < 3 and np.linalg.norm(p - [294,148,85]) < 1:
        n[0] += 1
        print("GRIP target", target, "hold_only", hold_only, "wp", wp and (wp.p.tolist(), wp.jaw, wp.dwell, wp.keep), "cands", [x[0].tolist() for x in out][:12], flush=True)
    return out
coop.CoopPlanner.candidates = cands
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try:
    P.plan()
except Exception as e:
    print("FAILED", str(e)[:200])
print("gripper wp", P.R["left"].i, P.R["left"].wp.p, "knife wp", P.R["right"].i, P.R["right"].wp.p)

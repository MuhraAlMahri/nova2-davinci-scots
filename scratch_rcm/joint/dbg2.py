import copy, sys, numpy as np
from nova2scots import config, synthesis, coop, tools, joint
setup, task, t_from = sys.argv[1], sys.argv[2], float(sys.argv[3])
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
orig = joint.JointReach.step
k = [0]
def step(self, P, p, q, s, targets, waiting):
    out = orig(self, P, p, q, s, targets, waiting)
    k[0] += 1
    if k[0]*0.1 >= t_from and k[0] % int(sys.argv[4] if len(sys.argv) > 4 else 3) == 0:
        g = {a: np.asarray(targets[a], float) for a in p}
        one = any(waiting.values()) and not all(waiting.values()); g = {a: (p[a] if waiting[a] else g[a]) for a in p}; h = self.costs(g, p, np.zeros((1,3)), np.zeros((1,3)), one)[2]
        print(round(k[0]*0.1,1), {a: p[a].tolist() for a in p}, "tg", {a: g[a].tolist() for a in p}, "wait", waiting, "here(gap,mid,R,L)", h,
              "u", None if out is None else {a: out[a][0].tolist() for a in out}, "gap", round(tools.gap(cfg, p["right"], p["left"]),1))
    return out
joint.JointReach.step = step
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t.get("coop") or {}, pairs="joint", field_strides=[0])
try: coop.coop_paths(cfg, t, log=lambda *x: None, controllers=ctrls)
except Exception as e: print("FAIL", str(e)[:300])

import copy, sys, numpy as np
from nova2scots import config, synthesis, coop, tools, joint
setup, task, t_at = sys.argv[1], sys.argv[2], float(sys.argv[3])
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
orig = joint.JointReach.step
k = [0]
def step(self, P, p, q, s, targets, waiting):
    k[0] += 1
    if abs(k[0]*0.1 - t_at) < 0.05:
        a = "right"; wp = P.R[a].wp; g = np.asarray(targets[a], float)
        safe = P.ctrl[a].safe_inputs(p[a]+P.off[a])
        mv = self.arm_moves(P, a, p, g, wp, waiting[a])
        best = safe[np.argsort(np.linalg.norm(g - (p[a] + 0.1*safe), axis=1))][:6]
        print("p", p[a], "target", g, "safe", len(safe), "moves", len(mv))
        print("closest safe:", best.tolist())
        mvb = mv[np.argsort(np.linalg.norm(g - (p[a] + 0.1*mv), axis=1))][:6]
        print("closest kept:", mvb.tolist())
        print("in wax now", P.wax_hit(a, p[a])[0] if P.wax is not None else None, "wax next for closest safe", P.wax_hit(a, p[a] + 0.1*best) if P.wax is not None else None)
        Z = P.u_prev[a]; print("u_prev", Z)
        raise SystemExit
    return orig(self, P, p, q, s, targets, waiting)
joint.JointReach.step = step
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t.get("coop") or {}, pairs="joint", field_strides=[0])
coop.coop_paths(cfg, t, log=lambda *x: None, controllers=ctrls)

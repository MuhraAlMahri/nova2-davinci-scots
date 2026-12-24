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
        g = {a: np.asarray(targets[a], float) for a in p}
        U = {a: self.arm_moves(P, a, p, g[a], None if P.R[a].done else P.R[a].wp, waiting[a]) for a in p}
        print("moves", {a: len(U[a]) for a in U}, "stats", self.stats)
        mx, sm, h = self.costs(g, p, U["right"], U["left"])
        ok = self.rel.pairs_ok(p["right"]-p["left"], U["right"], U["left"])
        print("here", h, "ok", ok.sum())
        Ur = U["right"]; il = 0
        vr = self.own["right"].value(g["right"]+self.off["right"], p["right"]+self.off["right"], Ur)
        vd = self.gap.value(g["right"]-g["left"], p["right"]-p["left"], Ur - U["left"][0])
        o = np.argsort(mx[:,0])
        for i in o[:15]: print(Ur[i].tolist(), "mx", mx[i,0], "R", vr[i], "gap", vd[i], "ok", ok[i,0])
        # IK on best
        for i in o[:5]:
            pn = p["right"] + 0.1*Ur[i]; qn = P.arm["right"].ik(pn + P.off["right"], q["right"])
            print("ik", Ur[i].tolist(), qn is not None and P.arm["right"].singularity_ok(qn))
        raise SystemExit
    return orig(self, P, p, q, s, targets, waiting)
joint.JointReach.step = step
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t.get("coop") or {}, pairs="joint", field_strides=[0])
coop.coop_paths(cfg, t, log=lambda *x: None, controllers=ctrls)

import copy, sys, numpy as np
from nova2scots import config, synthesis, coop, tools, joint
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
orig = joint.JointReach.step
def step(self, P, p, q, s, targets, waiting):
    out = orig(self, P, p, q, s, targets, waiting)
    if out is None:
        print("NONE at", {a: p[a].tolist() for a in p}, "targets", {a: np.asarray(targets[a]).tolist() for a in p}, "waiting", waiting)
        for a in ("right","left"):
            safe = P.ctrl[a].safe_inputs(p[a]+P.off[a]); wp = None if P.R[a].done else P.R[a].wp
            print(a, "safe", len(safe), "zero in safe", np.all(np.abs(safe)<1e-9,axis=1).any(), "u_prev", P.u_prev[a], "wp step", wp and wp.step,
                  "moves", len(self.arm_moves(P, a, p, np.asarray(targets[a],float), wp, waiting[a])))
            print("  safe sample", safe[np.argsort(np.linalg.norm(safe,axis=1))][:12].tolist())
        Ur = self.arm_moves(P,"right",p,np.asarray(targets["right"],float),P.R["right"].wp if not P.R["right"].done else None,waiting["right"])
        Ul = self.arm_moves(P,"left",p,np.asarray(targets["left"],float),P.R["left"].wp if not P.R["left"].done else None,waiting["left"])
        print("rel ok", self.rel.pairs_ok(p["right"]-p["left"],Ur,Ul).sum(), "of", len(Ur)*len(Ul))
    return out
joint.JointReach.step = step
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t.get("coop") or {}, pairs="joint", field_strides=[0])
try: coop.coop_paths(cfg, t, log=lambda *x: None, controllers=ctrls)
except Exception as e: print("FAIL", str(e)[:300])

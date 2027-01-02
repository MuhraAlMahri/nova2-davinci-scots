"""Phase 2 nominal plan of tube_cut_free_end with the joint step traced near the under-cut start."""
import numpy as np
from nova2scots import config, online, synthesis, joint
from nova2scots.coop import CoopPlanner
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"), "tube_cut_free_end")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "numpy")[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, "tube_cut_free_end", ctrls, log=lambda *a: None)
c2, t2, k2 = D.phases[1]
from nova2scots import rcm
rcm.set_blade("right", None); rcm.clear_blade()
orig = joint.JointReach._step
n = [0]
def traced(self, P, p, q, s, targets, waiting, wide):
    out = orig(self, P, p, q, s, targets, waiting, wide)
    a = "right"
    if np.linalg.norm(p[a] - np.array([302.0, 78.0, 76.0])) < 1.5 and n[0] < 0:
        n[0] += 1
        g = np.asarray(targets[a], float)
        U = self.arm_moves(P, a, p, g, P.R[a].wp, waiting[a], wide)
        ex = P.solid_avoid(a)
        v = self.own[a].value(g + P.off[a], p[a] + P.off[a], U, ex)
        h = self.own[a].here(g + P.off[a], p[a] + P.off[a], ex)
        o = np.argsort(v)[:8]
        print("t?", "p", p[a].tolist(), "target", g.tolist(), "wide", wide, "waiting", waiting, "here", h,
              "nU", len(U), flush=True)
        for i in o:
            print("   u", U[i].round(2).tolist(), "next", (p[a] + P.dt * U[i]).round(2).tolist(), "v", v[i], flush=True)
        print("   chosen", None if out is None else {k: out[k][0].round(2).tolist() for k in out}, flush=True)
        up = np.where(U[:, 2] > 0)[0]
        Ul = np.zeros((1, 3))
        ok = self.rel.pairs_ok(p["right"] - p["left"], U[up], Ul)
        print("   up moves", len(up), "pairs_ok", int(ok.sum()), flush=True)
        X = (p[a] + P.off[a] + self.T * U[up] - self.own[a].lb) / self.own[a].eta
        for i, xx in zip(up, X):
            print("     post", U[i].round(2).tolist(), "v", v[i], "cellcoord", np.round(xx, 9).tolist(), flush=True)
        for i in up[np.argsort(np.linalg.norm(g - (p[a] + P.dt * U[up]), axis=1))][:0]:
            pn = np.round(p[a] + P.dt * U[i], 6)
            qn = P.arm[a].ik(pn + P.off[a], q[a])
            print("     u", U[i].round(2).tolist(), "v", v[i], "ik", qn is not None and P.arm[a].singularity_ok(qn),
                  "pair", bool(self.rel.pairs_ok(p["right"] - p["left"], U[i:i+1], Ul)[0, 0]),
                  "shaftgap", round(float(P.chains.pair_gap(pn[None], p["left"][None])[0]), 2), flush=True)
    return out
joint.JointReach._step = traced
routes, _ = build_routes(c2, t2, k2)
P = CoopPlanner(c2, t2, k2, routes, lambda *a: None)
try:
    _, rep = P.plan()
    print("done", rep["duration_s"])
except RuntimeError as e:
    print("ERR", e)

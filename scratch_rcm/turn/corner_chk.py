"""Which mask blocks the reach-table cells around the under-cut start."""
import itertools
import numpy as np
from nova2scots import config, online, synthesis
from nova2scots.coop import CoopPlanner
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"), "tube_cut_free_end")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "numpy")[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, "tube_cut_free_end", ctrls, log=lambda *a: None)
c2, t2, k2 = D.phases[1]
routes, _ = build_routes(c2, t2, k2)
P = CoopPlanner(c2, t2, k2, routes, lambda *a: None)
P.p_now = {a: P.R[a].seg_from.copy() for a in ("right", "left")}
a = "right"; G = P.joint.own[a]; off = P.off[a]
name, M = P.solid_avoid(a)
bn, BM = P.blk_avoid(a)
cn, CM = P.chain_avoid(a)
half = 0.5 * float(np.linalg.norm(G.eta))
print("masks", name, "| setup_min", P.chains.setup_min, "work_min", P.chains.work_min, "half", round(half, 2))
for p in ([302, 78, 76], [302, 90, 76], [302, 120, 76]):
    k0 = np.floor((np.asarray(p, float) + off - G.lb) / G.eta).astype(int)
    for d in itertools.product((0, 1), repeat=3):
        k = tuple(k0 + np.array(d))
        c = G.lb + np.array(k) * G.eta - off
        s, w = P.chains.obstacle_gap(a, c[None])
        bt = P.chains.blade_tube_gap(a, c[None])[0]
        print(p, "cell", c.round(2).tolist(), "avoid", bool(M[k]), "blk", bool(BM[k]), "chain", bool(CM[k]),
              "setup", round(float(s[0]), 2), "work", round(float(w[0]), 2), "bt", round(float(bt), 2))
print("tube", {k: v for k, v in (P.chains.work.items() if isinstance(getattr(P.chains, "work", None), dict) else [])})

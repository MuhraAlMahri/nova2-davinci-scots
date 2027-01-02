import numpy as np
from nova2scots import config, online
from nova2scots.coop import CoopPlanner
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"), "tube_cut_free_end")
from nova2scots import synthesis
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "numpy")[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, "tube_cut_free_end", ctrls, log=lambda *a: None)
c2, t2, k2 = D.phases[1]
routes, _ = build_routes(c2, t2, k2)
P = CoopPlanner(c2, t2, k2, routes, lambda *a: None)
P.p_now = {a: P.R[a].seg_from.copy() for a in ("right", "left")}
name, M = P.solid_avoid("right")
G = P.joint.own["right"]; off = P.off["right"]
print("mask", name, "eta", G.eta, "lb", (G.lb - off).round(2))
def cell(p):
    k = np.round((np.asarray(p, float) + off - G.lb) / G.eta).astype(int)
    return tuple(k), (G.lb + k * G.eta - off).round(2)
for p in ([302,78,76],[302,76,76],[302,72,76],[300,70,76],[294,70,76],[288,70,76],[286,70,80],[286,70,90],[282,70,104],[302,100,76]):
    k, c = cell(p)
    blk = P.blk_hit("right", [c], shrink=0.5*float(np.max(G.eta)))[0]
    s, w = P.chains.obstacle_gap("right", np.array([c])) if P.chains else (None, None)
    bt = P.chains.blade_tube_gap("right", np.array([c]))[0] if P.chains else None
    print(p, "cell", c.tolist(), "avoid", bool(M[k]), "blk", bool(blk), "work", None if w is None else round(float(w[0]),1), "bt", None if bt is None else round(float(bt),2), "dom", bool(k2["right"].in_domain(c + off)))

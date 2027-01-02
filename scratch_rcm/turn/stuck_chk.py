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
p = {"right": np.array([302.0, 77.5, 75.25]), "left": np.array([294.0, 50.0, 85.0])}
P.p_now = p
q = {a: P.arm[a].ik(p[a] + P.off[a], P.arm[a].pivot.seed_near(p[a] + P.off[a])) for a in p}
P.q = q; P.s_now = {a: P.shaft(a, q[a]) for a in p}
wp = P.R["right"].wp
a = "right"; dt = P.dt
safe = P.ctrl[a].safe_inputs(p[a] + P.off[a]); nxt = p[a] + dt * safe
print("safe", len(safe), "toward target (dz>0, dy>=0):", int(((safe[:, 2] > 0) & (safe[:, 1] >= 0)).sum()))
cap = wp.step / dt
keep = np.all(np.abs(safe) <= cap + 1e-9, axis=1) & (np.linalg.norm(safe, axis=1) <= float(P.c.speed_3d_max) + 1e-9)
print("speed", int(keep.sum()))
b = ~P.blk_hit(a, nxt); print("blk ok", int((keep & b).sum()), "now in blk", bool(P.blk_hit(a, p[a])[0]))
ok = P.chains.obstacle_ok(a, nxt); print("chain ok", int((keep & b & ok).sum()))
bt = P.chains.blade_tube_gap(a, nxt); print("blade-tube min/max", bt.min().round(2), bt.max().round(2))
s_, w_ = P.chains.obstacle_gap(a, p[a]); print("now setup/work/bt", s_[0].round(2), w_[0].round(2), P.chains.blade_tube_gap(a, p[a])[0].round(2))
good = keep & b & ok
best = nxt[good][np.argsort(np.linalg.norm(nxt[good] - wp.p, axis=1))[:5]]
print("best next", best.round(2).tolist(), "target", wp.p.tolist())
from nova2scots import tools
pr, pl = p["right"], p["left"]
print("tools.gap", round(tools.gap(c2, pr, pl), 2), "threshold", tools.threshold(c2), "need", round(P.tool_need(0.0), 2) if hasattr(P, "tool_need") else None)
for x in best:
    print("next", x.tolist(), "gap", round(tools.gap(c2, x, pl), 2), "rel_in", P.rel_in(x, x - pl) if P.rel is not None else None,
          "chains pair", round(float(P.chains.pair_gap(np.array([x]), np.array([pl]))[0]), 2))
print("rel now", P.rel_in(pr, pr - pl))

import copy, numpy as np
from nova2scots import config, synthesis, coop, routes, tools
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.tube_cut)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try: P.plan()
except Exception as e: print("stop", str(e)[:200])
p = {a: np.asarray(P.trace[-1][1][a], float) for a in ("right", "left")}
d = p["right"] - p["left"]
Uk = np.asarray(P.ctrl["right"].safe_inputs(p["right"] + P.off["right"]), float)
Ug = np.asarray(P.ctrl["left"].safe_inputs(p["left"] + P.off["left"]), float)
ok = P.rel.pairs_ok(d, Uk, Ug)
nk, ng = np.linalg.norm(Uk, axis=1), np.linalg.norm(Ug, axis=1)
for cap in (9.0, 10.0, 1e9):
    m = ok & (nk[:, None] <= cap + 1e-9) & (ng[None, :] <= cap + 1e-9)
    print("cap", cap, "certified pairs", int(m.sum()))
    z = np.all(np.abs(Uk) < 1e-9, axis=1)
    print("  knife still, gripper moves:", [Ug[j].tolist() for j in np.where(m[z][0])[0]][:12])
    zg = np.all(np.abs(Ug) < 1e-9, axis=1)
    print("  gripper still, knife moves:", [Uk[i].tolist() for i in np.where(m[:, zg][:, 0])[0]][:12])
print("d", d, "gap", tools.gap(cfg, p["right"], p["left"]))
print("waiting", getattr(P, "waiting", None))
# is the knife-back / gripper-away pair certified and inside the margins?
for ku, gu in [((0,-2.5,0),(0,7.5,0)), ((0,-2.5,0),(0,7.5,2.5)), ((-2.5,0,0),(7.5,0,0)), ((0,0,2.5),(0,0,-7.5))]:
    ku, gu = np.array(ku, float), np.array(gu, float)
    okp = P.rel.pairs_ok(d, ku[None], gu[None])[0, 0]
    pn = {"right": p["right"] + P.dt * ku, "left": p["left"] + P.dt * gu}
    qn = {a: P.arm[a].ik(pn[a] + P.off[a], P.q[a]) for a in ("right", "left")}
    s_ = {a: P.shaft(a, qn[a]) for a in qn}
    print(ku, gu, "rel", okp, "margins", [round(v, 2) for v in P.margins(pn, s_, {"right": ku, "left": gu})], "stop", round(P.stop_margin(pn["right"], pn["left"], ku, gu), 2),
          "in arm ctrls", any(np.allclose(ku, u) for u in Uk), any(np.allclose(gu, u) for u in Ug))
print("now margins", P.margins(p, {a: P.shaft(a, P.q[a]) for a in ("right","left")}, P.u_prev), "u_prev", P.u_prev)

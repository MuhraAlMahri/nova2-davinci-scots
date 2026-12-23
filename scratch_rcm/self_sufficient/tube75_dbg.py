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
for cap in (8.0, 10.0, 1e9):
    m = ok & (nk[:, None] <= cap + 1e-9) & (ng[None, :] <= cap + 1e-9)
    print("cap", cap, "certified pairs", int(m.sum()))
    z = np.all(np.abs(Uk) < 1e-9, axis=1)
    print("  knife still, gripper moves:", [Ug[j].tolist() for j in np.where(m[z][0])[0]][:12])
    zg = np.all(np.abs(Ug) < 1e-9, axis=1)
    print("  gripper still, knife moves:", [Uk[i].tolist() for i in np.where(m[:, zg][:, 0])[0]][:12])
print("d", d, "gap", tools.gap(cfg, p["right"], p["left"]))
print("waiting", getattr(P, "waiting", None))

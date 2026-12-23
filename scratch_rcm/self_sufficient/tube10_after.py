import copy, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.tube_cut); t["coop"] = dict(t.coop, field_strides=[2])
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try: P.plan()
except Exception as e: print("stop", str(e)[:150])
for tt, pos, roles, tg, mt, ms in P.trace:
    if tt >= 16.5: print(tt, "knife", np.round(pos["right"], 1).tolist(), "| grip", np.round(pos["left"], 1).tolist(), "->", np.round(tg["left"]).tolist(), mt, ms, roles)
g = np.asarray(P.trace[-1][1]["left"]); k = np.asarray(P.trace[-1][1]["right"])
U = np.asarray(P.ctrl["left"].safe_inputs(g + P.off["left"]), float); U = U[np.linalg.norm(U, axis=1) <= 10 + 1e-9]
ok = P.rel.pairs_ok(k - g, np.zeros((1, 3)), U)[0]
print("gripper capped certified escape moves (knife still):", [u.tolist() for u in U[ok]])

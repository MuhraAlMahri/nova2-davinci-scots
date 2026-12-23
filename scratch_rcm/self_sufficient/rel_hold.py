import numpy as np
from nova2scots import config, synthesis, coop, routes, tools, relative
import copy
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
t = cfg.tasks.tube_cut
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
k = np.array([286.0, 103.5, 76.0]); g0 = np.array([294.0, 146.0, 84.0])
zero = np.zeros((1, 3))
for dy in range(-8, 30, 2):
    g = g0 + np.array([0, dy, 0])
    d = k - g
    print(f"gripper y {g[1]:.0f}: tool gap {tools.gap(cfg, k, g):5.1f} mm, hold certified {bool(P.rel.pairs_ok(d, zero, zero)[0,0])}, allowed rel inputs {int(P.rel.allowed_at(d).sum())}")
print("rel meta", {kk: P.rel.meta.get(kk) for kk in ("gap_min", "eta")})

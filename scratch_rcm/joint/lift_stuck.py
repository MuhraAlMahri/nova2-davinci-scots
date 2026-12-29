# tube_cut with grasp.lift_hold: gap from the gripper at its lifted hold to the knife on its way into cut A
import numpy as np, copy, sys
from nova2scots import config, synthesis, coop, tools
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_lift.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks["tube_cut"]); routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None)
G = np.array([294.0, 50.0, 114.5])
for x, y in ((286.0, 46.0), (302.0, 46.0), (277.5, 53.5)):
    for z in (76.0, 82.0, 86.0, 90.0, 95.0, 100.0, 110.0):
        R = np.array([[x, y, z]])
        print(x, y, z, "chains %.1f" % P.chains.pair_gap(R, G[None])[0], "tools.gap %.1f" % tools.gap(cfg, R[0], G),
              "rel_in", bool(P.rel_in(R[0], R[0] - G)))

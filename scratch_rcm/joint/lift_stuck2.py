# lift_hold at 8 mm: the gripper's way down to the tube's start beside the knife standing at cut A's start
import numpy as np, copy
from nova2scots import config, synthesis, coop, tools
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_lift.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks["tube_cut"]); routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None)
K = np.array([285.5, 46.25, 76.5])
for G in ([301.5, 54.75, 90.25], [298, 52, 87], [294, 50, 85], [294, 50, 100], [294, 50, 115]):
    G = np.array(G, float)
    print(G, "chains %.1f" % P.chains.pair_gap(K[None], G[None])[0], "rel_in", bool(P.rel_in(K, K - G)),
          "left work gap %.1f" % P.chains.obstacle_gap("left", G)[1][0])

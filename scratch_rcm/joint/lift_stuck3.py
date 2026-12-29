# lift_hold at 8 mm, stuck at 34.4 s: the knife above cut A's start, the gripper lifted. What refuses the way down?
import numpy as np, copy
from nova2scots import config, synthesis, coop, tools
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_lift.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks["tube_cut"]); routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None)
G = np.array([294.0, 50.0, 114.5])
print("entry_r", getattr(P.c, "entry_r", None))
for z in (83.5, 82.0, 80.0, 78.0, 76.0):
    K = np.array([286.0, 46.0, z])
    s_, w_ = P.chains.obstacle_gap("right", K)
    print(z, "pair %.1f" % P.chains.pair_gap(K[None], G[None])[0], "rel_in", bool(P.rel_in(K, K - G)),
          "own cert", bool(ctrls["right"].in_domain(K) if hasattr(ctrls["right"], "in_domain") else -1),
          "work %.1f setup %.1f" % (w_[0], s_[0]), "blk_hit", P.blk_hit("right", K)[0])

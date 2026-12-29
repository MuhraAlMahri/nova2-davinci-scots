# block front moved back to y 65 (the tube's start hangs free off it): gaps from the gripper at its hold (294, 50, z)
# to the knife on both cuts (y 63 - 152) and on its way down into each cut's start
import numpy as np, copy
from nova2scots import config, synthesis, coop
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_lift.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks["tube_cut"]); routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None)
for y0 in (63.0, 67.0):
    y = np.arange(y0, 152.01, 1.0)
    for gz in (85.0, 90.0, 95.0, 100.0, 105.0, 115.0):
        G = np.array([294.0, 50.0, gz])
        row = []
        for x in (286.0, 302.0):
            XR = np.c_[np.full_like(y, x), y, np.full_like(y, 76.0)]
            row.append("%.1f" % P.chains.pair_gap(XR, np.tile(G, (len(y), 1))).min())
        down = [min(P.chains.pair_gap(np.array([[x, y0, z]]), G[None])[0] for z in np.arange(76, 89, 2.0)) for x in (286.0, 302.0)]
        print("cuts from y", y0, "grip z", gz, "cuts A/B min", row, "way down A/B min %.1f / %.1f" % tuple(down))

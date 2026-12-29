# tube start overhanging the block's front: is the gripper certified there, and how close do the cuts come to it?
import numpy as np, copy
from nova2scots import config, synthesis, coop, tools
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_lift.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks["tube_cut"]); routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None)
y = np.arange(46.0, 152.01, 1.0)
for gy in (25.0, 30.0, 35.0):
    for gz in (85.0, 90.0, 95.0, 100.0, 105.0):
        G = np.array([294.0, gy, gz])
        cert = ctrls["left"].in_domain(G + P.off["left"])
        row = []
        for x in (286.0, 302.0):
            XR = np.c_[np.full_like(y, x), y, np.full_like(y, 76.0)]
            row.append("%.1f" % P.chains.pair_gap(XR, np.tile(G, (len(y), 1))).min())
        # the knife coming down over the cut starts (z 76 - 100)
        down = min(P.chains.pair_gap(np.array([[x, 46.0, z]]), G[None])[0] for x in (286.0, 302.0) for z in np.arange(76, 101, 2.0))
        print("grip y", gy, "z", gz, "certified", bool(cert), "cuts A/B min", row, "way down min %.1f" % down,
              "left work gap %.1f" % P.chains.obstacle_gap("left", G)[1][0])
for G in ([294.0, 50.0, 115.0], [294.0, 50.0, 85.0], [294.0, 46.0, 100.0], [294.0, 42.0, 100.0], [294.0, 38.0, 100.0]):
    G = np.array(G); print("check", G, bool(ctrls["left"].in_domain(G + P.off["left"])), bool(ctrls["left"].in_domain(G)))

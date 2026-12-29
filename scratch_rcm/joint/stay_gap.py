# tube_cut: if the gripper never moves (holds one point), how close do the knife's cuts come to it?
import numpy as np, copy
from nova2scots import config, synthesis, coop, tools
from nova2scots.routes import build_routes
cfg = config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml")
cfg = config.for_task(cfg, "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks["tube_cut"]); routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None)
print("threshold now", tools.threshold(cfg))
y = np.arange(46.0, 152.01, 1.0)
for hold in ([294.0, 50.0, 85.0], [294.0, 148.0, 85.0]):
    for x in (286.0, 302.0):
        XR = np.c_[np.full_like(y, x), y, np.full_like(y, 76.0)]
        XL = np.tile(hold, (len(y), 1))
        g = P.chains.pair_gap(XR, XL)
        gt = tools.gap_pairs(cfg, XR, XL)
        i = int(np.argmin(g))
        print("hold", hold[1], "cut x", x, "chains min %.1f mm at y %.0f" % (g[i], y[i]),
              "| tools.gap min %.1f" % np.min(gt), "| y where chains < 15:",
              (y[g < 15].min(), y[g < 15].max()) if (g < 15).any() else None)
print("--- gripper at the start, lifted: min gap along each whole cut, and first y with gap >= 6 / 15")
for z in (85.0, 95.0, 105.0, 115.0, 125.0):
    row = []
    for x in (286.0, 302.0):
        XR = np.c_[np.full_like(y, x), y, np.full_like(y, 76.0)]
        g = P.chains.pair_gap(XR, np.tile([294.0, 50.0, z], (len(y), 1)))
        f = lambda th: y[np.argmax(g >= th)] if (g >= th).any() else None
        row.append("x%.0f min %.1f (y>=%s for 6, y>=%s for 15)" % (x, g.min(), f(6), f(15)))
    print("z", z, " | ".join(row))

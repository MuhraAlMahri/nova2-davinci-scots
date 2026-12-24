import numpy as np, sys
from nova2scots import config, coop, relative, tools
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
c = coop.Params(cfg, cfg.tasks.tube_cut)
rel = relative.load_or_synthesize(cfg, tools.threshold(cfg) + float(c.tip_buffer), 2.5)
kn = np.array([286.75, 78.0, 75.75])
g = np.arange(-10, 10.01, 2.5); U = np.array([(a, b, cc) for a in g for b in g for cc in g]); Z = np.zeros((1, 3))
for gr in ([318.5, 66.5, 83.75], [310, 60, 84], [300, 52, 85], [294, 50, 85]):
    gr = np.array(gr, float); d = kn - gr
    ok = rel.pairs_ok(d, Z, U)[0]
    sl = ok & (np.abs(U).max(1) <= 7.5) & (np.linalg.norm(U, axis=1) <= 8)
    print(gr, "gap", round(tools.gap(cfg, kn, gr), 1), "gripper-only certified", ok.sum(), "slow", sl.sum(), "zero", bool(rel.pairs_ok(d, Z, Z)[0,0]),
          "toward target (slow)", U[sl][np.argsort(np.linalg.norm(np.array([294,50,85]) - (gr + 0.7*U[sl]), axis=1))][:3].tolist())

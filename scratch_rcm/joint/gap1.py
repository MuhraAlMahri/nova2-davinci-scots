import numpy as np
from nova2scots import config, synthesis, coop, relative, tools, joint
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
c = coop.Params(cfg, cfg.tasks.tube_cut)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
from nova2scots.geometry import arm_offset
rel = relative.load_or_synthesize(cfg, tools.threshold(cfg) + float(c.tip_buffer), 2.5)
J = joint.JointReach(cfg, rel, ctrls, {a: arm_offset(cfg, a) for a in ctrls})
kn = np.array([286.25, 78.0, 75.25]); gs = np.array([294.0, 50.0, 85.0]); g0 = np.array([294.0, 123.25, 85.0])
ds = kn - gs; d = kn - g0
for G in (J.gap, J.gap1):
    k = G.cell(ds); print(G.name, "target cell avoid", G.avoid[k], "avoid frac", G.avoid.mean())
    L = G.levels(ds); print(" here", L[G.cell(d)], "won", (L < joint.INF).sum(), "max", L[L<joint.INF].max())
# connectivity of dom1 along the straight y path at this x,z
for y in range(-70, 35, 5):
    dd = np.array([d[0], y, d[2]]); print(y, int(J.gap.avoid[J.gap.cell(dd)]), int(J.gap1.avoid[J.gap1.cell(dd)]), end=" | ")

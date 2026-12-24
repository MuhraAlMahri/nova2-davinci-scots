import numpy as np
from nova2scots import config, synthesis, coop, relative, tools, joint
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
c = coop.Params(cfg, cfg.tasks.tube_cut)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
rel = relative.load_or_synthesize(cfg, tools.threshold(cfg) + float(c.tip_buffer), 2.5)
J = joint.JointReach(cfg, rel, ctrls, {a: arm_offset(cfg, a) for a in ctrls}, log=lambda *x: None)
nxt = np.array([294., 50., 85.]); gp = np.array([294., 148., 85.]); Z = np.zeros((1, 3))
for y in range(46, 100, 4):
    xk = np.array([286., y, 76.]); dh = xk - nxt; dn = xk - gp
    zero = bool(rel.pairs_ok(dh, Z, Z)[0, 0]); cc = J.gap1.cell(dh); av = bool(J.gap1.avoid[cc])
    h = J.gap1.here(dh, dn) if not av else None
    print(y, "gap", round(tools.gap(cfg, xk, nxt), 1), "zero", zero, "gap1 avoid", av, "here", h, "gap at gripper now", round(tools.gap(cfg, xk, gp),1))

import numpy as np
from nova2scots import config, synthesis, tools, zoned
from nova2scots.arm import Arm
from nova2scots.chains import Chains
from nova2scots.geometry import arm_offset
cfg = config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"); cfg.tasks["tube_cut"]["tool_tip_error"] = 5.5
cfg = config.for_task(cfg, "tube_cut")
arms = {a: Arm(cfg, a) for a in ("right", "left")}; C = Chains(cfg, arms)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in ("right", "left")}
Z = zoned.ZonedRelative(cfg, tools.threshold(cfg), 2.5, ctrls, off, C, zone_mm=10, log=lambda *x: None)
g = np.array([294.75, 123.5, 84.25]); k = np.array([286.0, 82.5, 76.0]); d = k - g; q = Z.zone(k)
lo, hi = Z.zone_box(q); lo -= Z.ov; hi += Z.ov
S = np.unpackbits(Z.S[q], count=Z.n_x).reshape(tuple(Z.steps), order="F"); kc = Z.cell(d)
rng = np.random.default_rng(0); P = lo + rng.random((4000, 3)) * (hi - lo)
P = P[np.array([ctrls["right"].in_domain(x + off["right"]) for x in P])]
print("zone", lo, hi, "right samples in domain", len(P))
for dx in (-1, 0, 1):
  for dy in (-1, 0, 1):
    row = []
    for dz in (-1, 0, 1):
        c = kc + [dx, dy, dz]; dd = Z.lb + c * Z.eta
        DD = dd + (rng.random((len(P), 3)) - 0.5) * 2.5
        okL = np.array([ctrls["left"].in_domain(x - y + off["left"]) for x, y in zip(P, DD)])
        w = C.pair_gap(P[okL], P[okL] - DD[okL]).min() if okL.any() else np.inf
        row.append("S%d w%5.1f" % (S[tuple(c)], w))
    print(dx, dy, " | ".join(row))

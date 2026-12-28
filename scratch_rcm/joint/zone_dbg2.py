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
Z = zoned.ZonedRelative(cfg, tools.threshold(cfg), 2.5, ctrls, off, C, log=lambda *x: None)
g = np.array([294.75, 123.5, 84.25]); k = np.array([286.0, 80.0, 76.0]); d = k - g; q = Z.zone(k)
lib = zoned._lib(); doms = {}
for a in ("right", "left"):
    c = ctrls[a]; d3 = c.domain.reshape(tuple(c.steps), order="F")
    doms[a] = (np.ascontiguousarray(zoned._integral(d3).transpose(2, 1, 0)).reshape(-1), np.ascontiguousarray(c.domain.astype(np.uint8)), np.r_[np.asarray(c.lb, float), float(c.eta[0]), np.asarray(off[a], float)], np.asarray(c.steps, np.int32))
lo, hi = Z.zone_box(q); lo -= Z.ov; hi += Z.ov
free = np.empty(Z.n_x, np.uint8)
lib.zone_free(np.ascontiguousarray(lo), np.ascontiguousarray(hi), np.ascontiguousarray(Z.lb), Z.eta, np.asarray(Z.steps, np.int32), zoned._chain_vec(C, "right"), zoned._chain_vec(C, "left"), *doms["right"], *doms["left"], np.array([Z.gap_min, 2 * C.r, *Z.lip, Z.hmin]), free, 8)
S = np.unpackbits(Z.S[q], count=Z.n_x)
kc = Z.cell(d); print("zone", q, lo, hi, "d", d, "cell", kc)
F3 = free.reshape(tuple(Z.steps), order="F"); S3 = S.reshape(tuple(Z.steps), order="F")
for dz in (-1, 0, 1):
    print("dz", dz); print(" free\n", F3[kc[0]-3:kc[0]+4, kc[1]-3:kc[1]+4, kc[2]+dz].T); print(" S\n", S3[kc[0]-3:kc[0]+4, kc[1]-3:kc[1]+4, kc[2]+dz].T)
print("windows (unique)", np.unique(Z.win[:, :2], axis=0).tolist())

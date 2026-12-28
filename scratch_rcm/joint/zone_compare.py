# compare on random real poses: nominal-lean relative (now), worst case (coupled zones), per-zone switched
import sys, time, numpy as np
from nova2scots import config, synthesis, tools, zoned, relative
from nova2scots.arm import Arm
from nova2scots.chains import Chains
from nova2scots.geometry import arm_offset
setup, task = sys.argv[1], sys.argv[2]
cfg = config.load_setup(setup); cfg.tasks[task]["tool_tip_error"] = 5.5
cfg = config.for_task(cfg, task)
arms = {a: Arm(cfg, a) for a in ("right", "left")}
C = Chains(cfg, arms)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in ("right", "left")}
thr = tools.threshold(cfg)
Z = zoned.ZonedRelative(cfg, thr, 2.5, ctrls, off, C, log=lambda *x: None)
rel = relative.load_or_synthesize(cfg, thr, 2.5, log=lambda *x: None)
# per-zone own fixed points (no coupling)
lib = zoned._lib(); doms = {}
for a in ("right", "left"):
    c = ctrls[a]; d3 = c.domain.reshape(tuple(c.steps), order="F")
    doms[a] = (np.ascontiguousarray(zoned._integral(d3).transpose(2, 1, 0)).reshape(-1), np.ascontiguousarray(c.domain.astype(np.uint8)), np.r_[np.asarray(c.lb, float), float(c.eta[0]), np.asarray(off[a], float)], np.asarray(c.steps, np.int32))
par = np.array([thr, 2 * C.r, *Z.lip, Z.hmin]); dst = np.asarray(Z.steps, np.int32)
own = {}; t0 = time.time()
for q in Z.reach:
    lo, hi = Z.zone_box(q); o = 2.0
    out = np.empty(Z.n_x, np.uint8)
    lib.zone_free(np.ascontiguousarray(lo - o), np.ascontiguousarray(hi + o), np.ascontiguousarray(Z.lb), Z.eta, dst, zoned._chain_vec(C, "right"), zoned._chain_vec(C, "left"), *doms["right"], *doms["left"], par, out, 8)
    while lib.pre_step(out.copy(), out, dst, Z.win, len(Z.win), 8):
        pass
    own[q] = out
print("per-zone own fixed points %.0f s; certified per zone mean %.0f min %d max %d" % (time.time() - t0, np.mean([v.sum() for v in own.values()]), min(v.sum() for v in own.values()), max(v.sum() for v in own.values())))
rng = np.random.default_rng(2); n = 400000
idx = rng.choice(np.flatnonzero(ctrls["right"].domain), n); k = np.stack(np.unravel_index(idx, tuple(ctrls["right"].steps), order="F"), 1)
PR = ctrls["right"].lb + k * ctrls["right"].eta - off["right"] + (rng.random((n, 3)) - 0.5) * 2.5
PL = PR - (rng.random((n, 3)) * 100 - 50)
okL = np.array([ctrls["left"].in_domain(x + off["left"]) for x in PL]); PR, PL = PR[okL], PL[okL]
g = C.pair_gap(PR, PL); D = PR - PL
kk = np.floor((D - Z.lb) / Z.eta + 0.5).astype(int); fl = kk[:, 0] + Z.steps[0] * (kk[:, 1] + Z.steps[1] * kk[:, 2])
zq = [Z.zone(x) for x in PR]
c_nom = np.array([rel.in_domain(x) for x in D])
c_worst = np.array([Z.in_domain(a, x) for a, x in zip(PR, D)])
c_zone = np.array([own[q][f] == 1 for q, f in zip(zq, fl)])
safe = g >= thr
for name, c in (("nominal lean (now)", c_nom), ("zones in SCOTS (worst case)", c_worst), ("zones switched by the tip", c_zone)):
    print("%-30s certified but too close: %5d   safe but refused: %5d of %d (with >= 5 mm to spare: %d)" % (name, (c & ~safe).sum(), (~c & safe).sum(), safe.sum(), (~c & (g >= thr + 5)).sum()))

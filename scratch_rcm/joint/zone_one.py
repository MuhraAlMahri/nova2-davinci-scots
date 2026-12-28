# one zone: time and check of the C kernel against random real poses (chains.py)
import sys, time, numpy as np
from nova2scots import config, synthesis, tools, zoned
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
Z = zoned.ZonedRelative.__new__(zoned.ZonedRelative)
# reuse __init__ pieces without building: monkeypatch _build to do one zone
def one(self):
    lib = zoned._lib(); q = int(sys.argv[3]) if len(sys.argv) > 3 else None
    import types
    doms = {}
    for a in ("right", "left"):
        c = self.ctrls[a]; d3 = c.domain.reshape(tuple(c.steps), order="F")
        I = np.ascontiguousarray(zoned._integral(d3).transpose(2, 1, 0)).reshape(-1)
        doms[a] = (I, np.ascontiguousarray(c.domain.astype(np.uint8)), np.r_[np.asarray(c.lb, float), float(c.eta[0]), np.asarray(self.off[a], float)], np.asarray(c.steps, np.int32))
    p = np.array([330., 120., 140.]); k = np.floor((p - self.zlo) / self.zmm).astype(int); q = int(k[0] + self.zn[0] * (k[1] + self.zn[1] * k[2]))
    lo, hi = self.zone_box(q); print("zone", q, lo, hi, "zones", self.zn)
    out = np.empty(self.n_x, np.uint8); t0 = time.time()
    ev = lib.zone_free(np.ascontiguousarray(lo), np.ascontiguousarray(hi), np.ascontiguousarray(self.lb), self.eta, np.asarray(self.steps, np.int32), zoned._chain_vec(self.chains, "right"), zoned._chain_vec(self.chains, "left"), *doms["right"], *doms["left"], np.array([self.gap_min, 2 * self.chains.r, *self.lip, self.hmin]), out, 8)
    print("one zone: %.2f s, %d evals, free %d of %d" % (time.time() - t0, ev, out.sum(), self.n_x))
    # check: random poses in the zone and domains: a cell marked free must have gap >= thr
    rng = np.random.default_rng(1); n = 2000000
    PR = lo + rng.random((n, 3)) * (hi - lo); PL = PR - (rng.random((n, 3)) * 120 - 60)
    okR = np.array([self.ctrls["right"].in_domain(x + self.off["right"]) for x in PR[:200000]])
    PR, PL = PR[:200000][okR], PL[:200000][okR]
    okL = np.array([self.ctrls["left"].in_domain(x + self.off["left"]) for x in PL]); PR, PL = PR[okL], PL[okL]
    D = PR - PL; kk = np.floor((D - self.lb) / self.eta + 0.5).astype(int); fl = kk[:, 0] + self.steps[0] * (kk[:, 1] + self.steps[1] * kk[:, 2])
    g = self.chains.pair_gap(PR, PL)
    bad = (out[fl] == 1) & (g < self.gap_min)
    print("checked poses", len(PR), "too close", (g < self.gap_min).sum(), "of them marked free (must be 0):", bad.sum())
    print("marked unsafe but every sampled pose in that cell ok: (conservatism) cells", len(set(fl[(out[fl] == 0)]) - set(fl[g < self.gap_min])))
    sys.exit()
zoned.ZonedRelative._build = one
Z.__init__(cfg, tools.threshold(cfg), 2.5, ctrls, off, C, log=print)

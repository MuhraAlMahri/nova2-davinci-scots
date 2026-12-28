# how fast the real shaft gap changes when both tips move together (fixed d): the zones' margin
import sys, numpy as np
from nova2scots import config, synthesis
from nova2scots.arm import Arm
from nova2scots.chains import Chains
setup, task = sys.argv[1], sys.argv[2]
cfg = config.load_setup(setup); cfg.tasks[task]["tool_tip_error"] = 5.5
cfg = config.for_task(cfg, task)
arms = {a: Arm(cfg, a) for a in ("right", "left")}
C = Chains(cfg, arms)
ctr = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
from nova2scots.geometry import arm_offset
rng = np.random.default_rng(0)
def dom_pts(a, n):      # tips in arm a's certified domain (world)
    c = ctr[a]; idx = np.flatnonzero(c.domain); idx = rng.choice(idx, n)
    k = np.stack(np.unravel_index(idx, tuple(c.steps), order="F"), 1)
    return c.lb + k * c.eta - arm_offset(cfg, a)
PR = dom_pts("right", 400000); PL = dom_pts("left", 400000)
g = C.pair_gap(PR, PL); m = (g < 40) & (g > -20); PR, PL = PR[m], PL[m]; print("pairs near", m.sum())
for s in (2.0, 5.0, 10.0, 20.0):
    D = rng.normal(size=PR.shape); D = s * D / np.linalg.norm(D, axis=1, keepdims=True)
    g0 = C.pair_gap(PR, PL); g1 = C.pair_gap(PR + D, PL + D); r = np.abs(g1 - g0) / s
    print("move %4.1f mm: |dgap|/|move| p50 %.3f p99 %.3f p99.9 %.3f max %.3f" % (s, *np.percentile(r, [50, 99, 99.9]), r.max()))
    D2 = rng.normal(size=PR.shape); D2 = s * D2 / np.linalg.norm(D2, axis=1, keepdims=True)
    r2 = np.abs(C.pair_gap(PR, PL + D2) - g0) / s
    print("   left only:            p50 %.3f p99 %.3f max %.3f" % (*np.percentile(r2, [50, 99]), r2.max()))
lo = PR.min(0); hi = PR.max(0); print("right tips near: box", lo.round(), hi.round())

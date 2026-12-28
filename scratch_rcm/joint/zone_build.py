# build the zoned relative controller of a task (cached), check random real poses against it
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
t0 = time.time(); Z = zoned.ZonedRelative(cfg, tools.threshold(cfg), 2.5, ctrls, off, C); print("ready %.1f s" % (time.time() - t0), Z.meta)
rng = np.random.default_rng(2); n = 400000
idx = rng.choice(np.flatnonzero(ctrls["right"].domain), n); k = np.stack(np.unravel_index(idx, tuple(ctrls["right"].steps), order="F"), 1)
PR = ctrls["right"].lb + k * ctrls["right"].eta - off["right"] + (rng.random((n, 3)) - 0.5) * 2.5
PL = PR - (rng.random((n, 3)) * 100 - 50)
okL = np.array([ctrls["left"].in_domain(x + off["left"]) for x in PL]); PR, PL = PR[okL], PL[okL]
g = C.pair_gap(PR, PL)
t0 = time.time(); dom = np.array([Z.in_domain(a, a - b) for a, b in zip(PR, PL)]); dt = (time.time() - t0) / len(PR)
print("poses", len(PR), "in a certified (zone, cell):", dom.sum(), "of them too close (must be 0):", (dom & (g < Z.gap_min)).sum())
print("safe poses (gap >= %.0f) not certified: %d of %d" % (Z.gap_min, (~dom & (g >= Z.gap_min)).sum(), (g >= Z.gap_min).sum()),
      " with gap >= +5: %d" % (~dom & (g >= Z.gap_min + 5)).sum(), " >= +10: %d" % (~dom & (g >= Z.gap_min + 10)).sum())
print("lookup %.2f ms" % (dt * 1e3))

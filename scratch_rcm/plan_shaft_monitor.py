"""The runtime's shafts monitor (with braking at the planned speed) evaluated on the PLAN itself (perfect tracking)."""
import numpy as np
from nova2scots import config, monitors as mon
from nova2scots.arm import Arm
from nova2scots.coop import arm_offset
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
d = np.load("results/sim/tube_cut/ticks.npz"); t = d["t"]
arms = {a: Arm(cfg, a) for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in arms}
q = {a: arms[a].q_start for a in arms}
worst = []
for i in range(0, len(t), 2):
    sh, u = {}, {}
    for a in arms:
        ref = d[f"{a}_ref"]
        p = ref[i]
        q[a] = arms[a].ik(p + off[a], q[a])
        tip, end = arms[a].shaft(q[a])
        sh[a] = (tip - off[a], end - off[a])
        j = min(i + 1, len(t) - 1); k = max(i - 1, 0)
        u[a] = (ref[j] - ref[k]) / max(t[j] - t[k], 1e-6)
    r0 = mon.shafts(sh["right"], sh["left"], cfg)
    r1 = mon.shafts(sh["right"], sh["left"], cfg, u["right"], u["left"])
    worst.append((r1.value - r1.threshold, t[i], r1.value, r1.threshold, r0.value - r0.threshold, str(getattr(r1, "which", getattr(r1, "detail", "")))))
worst.sort()
print("plan, perfect tracking: shafts monitor margin (value - threshold, with braking at the planned speed)")
for w in worst[:6]:
    print(f"  t {w[1]:6.2f}: margin {w[0]:5.1f} (value {w[2]:.1f}, threshold {w[3]:.1f}; at rest margin {w[4]:.1f}) {w[5]}")
print("ticks with margin < 0:", sum(1 for w in worst if w[0] < 0), "of", len(worst))

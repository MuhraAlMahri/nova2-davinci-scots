# sizes for zoned relative controllers: grid, ports, chain lengths, distances tip->port over the workspace
import sys, numpy as np
from nova2scots import config, tools
from nova2scots.arm import Arm
from nova2scots.chains import Chains
from nova2scots import relative
setup, task = sys.argv[1], sys.argv[2]
cfg = config.load_setup(setup); cfg.tasks[task]["tool_tip_error"] = 5.5
cfg = config.for_task(cfg, task)
ws = cfg.task.workspace; print("workspace", ws.x, ws.y, ws.z)
arms = {a: Arm(cfg, a) for a in ("right", "left")}
C = Chains(cfg, arms); print("kinds", C.kind, "L", C.L, "e", C.e)
lo = np.array([ws.x[0], ws.y[0], ws.z[0]]); hi = np.array([ws.x[1], ws.y[1], ws.z[1]])
g = np.stack(np.meshgrid(*[np.linspace(lo[i], hi[i], 9) for i in range(3)]), -1).reshape(-1, 3)
for a in C.port: r = np.linalg.norm(g - C.port[a], axis=1); print(a, "rho", r.min(), r.max(), "K", max(1, C.L[a] / r.min() - 1))
pr_steps = relative.grid_steps(lo - hi, hi - lo, 2.5); print("rel steps", pr_steps, np.prod(pr_steps))

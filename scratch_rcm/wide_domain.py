"""Which route points / starts of the wide wax task are in each arm's certified domain (hold certified)."""
import sys; from pathlib import Path; sys.path.insert(0, str(Path.cwd()))
import numpy as np
from nova2scots import config, synthesis, routes
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
C = {a: synthesis.load_or_synthesize(cfg, a, "pfaces", log=lambda *_: None)[0] for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in C}
def ok(a, p):
    p = np.asarray(p, float) + off[a]
    if not C[a].in_domain(p): return " "
    s = C[a].safe_inputs(p)
    return "#" if np.any(np.all(np.abs(s) < 1e-9, axis=1)) else "-"
task = cfg.tasks.wax_layers
start = {a: np.asarray(task[f"start_{a}"], float) for a in ("right", "left")}
r, info = routes.wax_layers_routes(cfg, task, start)
for a in r:
    bad = [(np.round(w.p, 1).tolist(), ok(a, w.p)) for w in r[a][1] if ok(a, w.p) != "#"]
    print(a, "start", ok(a, start[a]), "route points not hold-certified:", len(bad), bad[:12])
if len(sys.argv) > 1:
    a = sys.argv[1]; z = float(sys.argv[2])
    xs = np.arange(240, 431, 5.0)
    print(a, "z", z, "x", xs[0], "..", xs[-1])
    for y in np.arange(40, 231, 5.0):
        print(f"y {y:5.0f} " + "".join(ok(a, (x, y, z)) for x in xs))

"""Where each arm's safety controller holds (zero input certified) / is in its domain, over the wide wax."""
import sys; from pathlib import Path; sys.path.insert(0, str(Path.cwd()))
import numpy as np
from nova2scots import config, synthesis
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup(sys.argv[1] if len(sys.argv) > 1 else "task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
C = {a: synthesis.load_or_synthesize(cfg, a, "pfaces", log=lambda *_: None)[0] for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in C}
def ch(a, p):
    p = np.asarray(p, float) + off[a]
    if not C[a].in_domain(p): return " "
    s = C[a].safe_inputs(p)
    return "#" if np.any(np.all(np.abs(s) < 1e-9, axis=1)) else "-"
xs = np.arange(276, 358, 2.0)
print("x", xs[0], "..", xs[-1], "step 2; '#' hold certified, '-' domain only, ' ' not certified")
for y in (97.3, 119.3):
    for z in (100, 102, 104, 106, 108, 109, 110, 112, 114):
        print(f"knife y {y} z {z:3d}: " + "".join(ch("right", (x, y, z)) for x in xs))
for z in (104, 106, 108, 110, 114, 118):
    for y in (102, 108, 113, 119, 124, 130, 135, 141):
        print(f"nozzle y {y} z {z}: " + "".join(ch("left", (x, y, z)) for x in xs))

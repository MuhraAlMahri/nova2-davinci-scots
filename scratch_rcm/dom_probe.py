import sys, numpy as np
from nova2scots import config, synthesis
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
c = synthesis.load_or_synthesize(cfg, "left", "auto", log=lambda *x: None)[0]
off = arm_offset(cfg, "left")
for z in (108, 114, 120):
    print("z", z)
    for y in range(110, 146, 2):
        print(f"  y{y:4d} " + "".join("#" if c.in_domain(np.array([x, y, z], float) + off) else "." for x in range(290, 350, 2)))

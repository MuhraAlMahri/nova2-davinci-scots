"""Plan the wax and list the plan check's uncertified sub-steps (arm, time, position, input)."""
import numpy as np
from nova2scots import config, synthesis, plan as planning
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
paths, rep = planning.plan_task(cfg, "wax_layers", "auto", log=lambda *x: None)
dt = cfg.timing.delta
for arm, path in paths.items():
    off = arm_offset(cfg, arm)
    for k, u in enumerate(path["u"]):
        n = int(round((path["t"][k + 1] - path["t"][k]) / dt))
        x = path["p"][k] + off
        for j in range(n):
            safe = ctrls[arm].safe_inputs(x + j * dt * u)
            if not len(safe) or not np.any(np.all(np.isclose(safe, u), axis=1)):
                print(arm, round(path["t"][k] + j * dt, 1), (x + j * dt * u - off).round(1), u, "n_safe", len(safe))

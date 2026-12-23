"""Plan wax_layers and print each planned sub-step whose input its arm's safety controller does not certify."""
import numpy as np
from pathlib import Path
from nova2scots import config, synthesis
from nova2scots import plan as planning
from nova2scots.geometry import arm_offset
planning.OUT = Path("scratch_rcm/plan_cache_dbg")
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
_check = planning.check
def check(cfg_, paths, controllers):
    for arm, path in paths.items():
        off, ctrl, dt = arm_offset(cfg_, arm), controllers[arm], cfg_.timing.delta
        for k, u in enumerate(path["u"]):
            n = int(round((path["t"][k + 1] - path["t"][k]) / dt))
            for j in range(n):
                x = path["p"][k] + off + j * dt * u
                safe = ctrl.safe_inputs(x)
                if not len(safe) or not np.any(np.all(np.isclose(safe, u), axis=1)):
                    zero = len(safe) and np.any(np.all(np.abs(safe) < 1e-9, axis=1))
                    print(f"UNCERT {arm} t {path['t'][k] + j*dt:.1f} p {np.round(x - off, 2).tolist()} u {u.tolist()} "
                          f"n_safe {len(safe)} zero_ok {bool(zero)} in_dom {ctrl.in_domain(x)}", flush=True)
    return _check(cfg_, paths, controllers)
planning.check = check
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *_: None)[0] for a in ("right", "left")}
try:
    planning.load_or_make_plan(cfg, ctrls, "wax_layers", "auto")
except RuntimeError as e:
    print("ERR", str(e)[:200])

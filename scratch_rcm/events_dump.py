"""Run the wax plan, and on failure too print the planner's events and a 2 s trace. Usage: python events_dump.py [max_s]"""
import sys
import numpy as np
from pathlib import Path
from nova2scots import config, synthesis, coop
from nova2scots import plan as planning
planning.OUT = Path("scratch_rcm/plan_cache_dbg")
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
if len(sys.argv) > 1:
    cfg.tasks.wax_layers.coop.max_s = float(sys.argv[1])
got = []
_plan = coop.CoopPlanner.plan
def plan(self):
    got.append(self)
    try:
        return _plan(self)
    finally:
        print("==== planner run", len(got))
        for e in self.events:
            print("  ", {k: (np.round(v, 1).tolist() if isinstance(v, np.ndarray) else v) for k, v in e.items()})
        tr = self.trace
        np.savez("scratch_rcm/plan_trace_dbg.npz", K=np.array([x[1]["right"] for x in tr]), N=np.array([x[1]["left"] for x in tr]))
        for i in range(0, len(tr), 20):
            print(f"  t {i*0.1:6.1f} K {np.round(tr[i][1]['right'],0).tolist()} N {np.round(tr[i][1]['left'],0).tolist()}"
                  f"  iK {self.R['right'].i} iN {self.R['left'].i}" if i + 20 >= len(tr) else
                  f"  t {i*0.1:6.1f} K {np.round(tr[i][1]['right'],0).tolist()} N {np.round(tr[i][1]['left'],0).tolist()}")
        raise SystemExit(0)
coop.CoopPlanner.plan = plan
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
planning.load_or_make_plan(cfg, ctrls, "wax_layers", "auto")

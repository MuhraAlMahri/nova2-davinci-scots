"""Log the nozzle's candidate moves near its stall point."""
import runpy, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from nova2scots import coop
oc = coop.CoopPlanner.candidates
n = [0]
def cand(self, a, p, q, target, wp, **kw):
    out = oc(self, a, p, q, target, wp, **kw)
    if a == "left" and np.linalg.norm(np.asarray(p) - [341, 83, 126]) < 0.6 and n[0] < 4:
        n[0] += 1
        print("CAND p", np.round(p, 2).tolist(), "target", np.round(target, 1).tolist(),
              "wp", None if wp is None else (wp.p.tolist(), wp.straight), kw,
              "->", [(x[0].round(1).tolist(), np.round(x[1], 1).tolist()) for x in out[:6]], flush=True)
    return out
coop.CoopPlanner.candidates = cand
sys.argv = ["scripts/run_sim.py"] + sys.argv[1:]
runpy.run_path("scripts/run_sim.py", run_name="__main__")

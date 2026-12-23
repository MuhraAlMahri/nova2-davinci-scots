import runpy, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from nova2scots import coop, relative
AT = np.array([340., 124, 80])
oc = coop.CoopPlanner.candidates
n = [0]
def cands(self, a, p, q, target, wp, hold_only=False, cap=None):
    out = oc(self, a, p, q, target, wp, hold_only=hold_only, cap=cap)
    if a == "right" and np.linalg.norm(p - AT) < 0.5 and n[0] < 2:
        n[0] += 1
        print("KNIFE target", target, "wp step", getattr(wp, "step", None), "hold_only", hold_only, "cap", cap,
              "u_prev", self.u_prev[a], "cands", [x[0].tolist() for x in out], flush=True)
    if a == "left" and n[0] and n[0] < 3:
        print("GRIP cands", [x[0].tolist() for x in out], "hold_only", hold_only, flush=True)
    return out
coop.CoopPlanner.candidates = cands
sys.argv = ["scripts/run_sim.py"] + sys.argv[1:]
runpy.run_path("scripts/run_sim.py", run_name="__main__")

"""Log, near a given knife position, the SCOTS-certified pairs and their shaft margins (coop.pairs = scots)."""
import runpy, sys, os
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from nova2scots import coop
AT = np.array([float(v) for v in os.environ.get("AT", "340,124,80").split(",")])
om = coop.CoopPlanner.margins
n = [0]
def margins(self, p, s):
    tip, sh = om(self, p, s)
    if np.linalg.norm(p["right"] - AT) < 2.0 and n[0] < 12:
        n[0] += 1
        print(f"PAIR knife {p['right']} gripper {p['left']} tip {tip:.2f} sh {sh:.2f}", flush=True)
    return tip, sh
coop.CoopPlanner.margins = margins
sys.argv = ["scripts/run_sim.py"] + sys.argv[1:]
runpy.run_path("scripts/run_sim.py", run_name="__main__")

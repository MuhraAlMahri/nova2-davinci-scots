"""Trace both tips every 0.5 s of plan time and the planner's events (coop.pairs: scots)."""
import runpy, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from nova2scots import coop
oc = coop.CoopPlanner.candidates
st = {"n": 0, "last": {}}
def cands(self, a, p, q, target, wp, hold_only=False, cap=None):
    out = oc(self, a, p, q, target, wp, hold_only=hold_only, cap=cap)
    st["last"][a] = (np.round(p, 1).tolist(), np.round(target, 1).tolist(), hold_only, len(out))
    if a == "left":
        st["n"] += 1
        if st["n"] % 5 == 0 and st["n"] < 6000:
            r, l = st["last"].get("right"), st["last"]["left"]
            print(f"TRACE {st['n']/10:6.1f}s K {r[0]}->{r[1]} hold{int(r[2])} n{r[3]} | N {l[0]}->{l[1]} hold{int(l[2])} n{l[3]}", flush=True)
    return out
coop.CoopPlanner.candidates = cands
sys.argv = ["scripts/run_sim.py"] + sys.argv[1:]
runpy.run_path("scripts/run_sim.py", run_name="__main__")

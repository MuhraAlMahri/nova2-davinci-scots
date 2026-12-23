"""Plan rope_cut and log why the planner elects at the start of the second leg (margins < 1 mm, empty candidates)."""
import runpy, sys
from pathlib import Path
sys.path.insert(0, str(Path.cwd()))
from nova2scots import coop
n = [0]
om, oc = coop.CoopPlanner.margins, coop.CoopPlanner.candidates
def margins(self, p, s):
    tip, sh = om(self, p, s)
    if min(tip, sh) < 1.0 and p["right"][2] < 80 and p["left"][2] >= 128 and n[0] < 10:
        n[0] += 1; print(f"LOW tip {tip:.2f} sh {sh:.2f} knife {p['right']} grip {p['left']}", flush=True)
    return tip, sh
def candidates(self, a, p, q, target, wp, hold_only=False, cap=None):
    c = oc(self, a, p, q, target, wp, hold_only, cap)
    if not c and n[0] < 20:
        n[0] += 1; print(f"EMPTY {a} at {p} target {target} hold_only {hold_only}", flush=True)
    return c
coop.CoopPlanner.margins, coop.CoopPlanner.candidates = margins, candidates
sys.argv = ["scripts/run_sim.py"] + sys.argv[1:]
runpy.run_path("scripts/run_sim.py", run_name="__main__")

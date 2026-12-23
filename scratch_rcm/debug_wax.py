"""Plan wax_layers and log the planner's short margins (which pair) near the stall."""
import runpy, sys
from pathlib import Path
sys.path.insert(0, str(Path.cwd()))
from nova2scots import coop, monitors as mon
n = [0]
om = coop.CoopPlanner.margins
def margins(self, p, s):
    tip, sh = om(self, p, s)
    if min(tip, sh) < 0.5 and n[0] < 6:
        n[0] += 1
        r = mon.shafts(s["right"], s["left"], self.cfg)
        print(f"SHORT tip {tip:.2f} sh {sh:.2f} knife {p['right']} nozzle {p['left']} shafts {r.value:.2f} {getattr(r,'note',None)}", flush=True)
    return tip, sh
coop.CoopPlanner.margins = margins
sys.argv = ["scripts/run_sim.py"] + sys.argv[1:]
runpy.run_path("scripts/run_sim.py", run_name="__main__")

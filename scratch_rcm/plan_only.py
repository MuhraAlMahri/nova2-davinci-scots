"""Plan wax_layers only (no execution): print a 1 s timeline (B both move, K knife only, N nozzle only, . none),
the planner events, and the plan check line. Usage: PYTHONPATH=. python scratch_rcm/plan_only.py [setup] [task]"""
import sys
import numpy as np
from nova2scots import config, synthesis, coop
from nova2scots import plan as planning
from pathlib import Path
planning.OUT = Path(sys.argv[3] if len(sys.argv) > 3 else "scratch_rcm/plan_cache")          # never the repo cache
setup = sys.argv[1] if len(sys.argv) > 1 else "task_setups/wax_layers/params_wax_layers.yaml"
task = sys.argv[2] if len(sys.argv) > 2 else "wax_layers"
cfg = config.for_task(config.load_setup(setup), task)
got = {}
_plan = coop.CoopPlanner.plan
def plan(self):
    got["pl"] = self
    return _plan(self)
coop.CoopPlanner.plan = plan
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
p = planning.load_or_make_plan(cfg, ctrls, task, "auto")
c = p["report"]["checks"]
print(f"{p['source']}: {c['duration_s']:.1f} s; tips >= {c['min_tip_separation']:.1f}, {c['uncertified_substeps']} of {c['substeps']} uncertified")
rep = p["report"].get("plan", p["report"]).get("coop") or p["report"].get("coop")
if "pl" in got:
    tr = got["pl"].trace
    P = {a: np.array([x[1][a] for x in tr]) for a in ("right", "left")}
    mv = {a: np.r_[np.linalg.norm(np.diff(P[a], axis=0), axis=1) > 0, False] for a in P}
    s = ""
    for i in range(0, len(tr), 10):
        r, l = mv["right"][i:i + 10].mean() > .5, mv["left"][i:i + 10].mean() > .5
        s += "B" if r and l else "K" if r else "N" if l else "."
    print("timeline (1 char = 1 s):")
    for i in range(0, len(s), 60):
        print(f"  {i:4d}s {s[i:i+60]}")
    for a in P:
        print(a, "moving", round(mv[a].sum() * 0.1, 1), "s")
    print("both", round((mv['right'] & mv['left']).sum() * 0.1, 1), "s of", round(len(tr) * 0.1, 1))
    for e in got["pl"].events:
        if e["event"] in ("elect", "release", "make_way", "rejoin", "flip"):
            print("  ", e["t"], e["event"], e.get("leader") or e.get("arm"), e.get("how", ""), e.get("rule", ""))
    import pickle
    pickle.dump({"trace": tr, "events": got["pl"].events,
                 "wps": {a: [(w.p.tolist(), w.sync, w.keep, w.contact) for w in got["pl"].R[a].wps] for a in P}},
                open("scratch_rcm/plan_trace.pkl", "wb"))
    for e in got["pl"].events:
        if e["event"] == "elect":
            i = int(round(e["t"] / 0.1))
            for j in (i - 40, i - 20, i):
                print(f"   t {tr[j][0]:6.1f} K {np.round(tr[j][1]['right'],0).tolist()} -> {np.round(tr[j][3]['right'],0).tolist()}"
                      f" | N {np.round(tr[j][1]['left'],0).tolist()} -> {np.round(tr[j][3]['left'],0).tolist()} tip {tr[j][4]}")

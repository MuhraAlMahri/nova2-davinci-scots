# wax_layers online: which planner steps take > 20 ms with every table loaded and frozen (as online.prepare), on the
# model, and what they spend the time on (cProfile of the slow steps only)
import os, time, cProfile, pstats, io, numpy as np
from nova2scots import config, synthesis
from nova2scots.online import OnlineDriver
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_wax_layers_joint.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
D = OnlineDriver(cfg, "wax_layers", ctrls, log=lambda *x: None)
print(D.prepare())
P = D.planner
adv = P.advance
PROF = os.environ.get("PROF") == "1"
st = {"t": None, "prof": None}; slow = []; all_ = []; stats = None
def timed(p):
    global stats
    now = time.perf_counter()
    if st["t"] is not None:                       # one loop iteration: from the last advance to this one
        st["prof"].disable()
        dt = now - st["t"]; all_.append(dt)
        if dt > float(os.environ.get("SLOW", "0.02")):
            slow.append((round(P.trace[-1][0] if P.trace else 0, 1), round(dt * 1e3)))
            if PROF: stats = pstats.Stats(st["prof"]) if stats is None else (stats.add(st["prof"]) or stats)
    st["t"] = now; st["prof"] = cProfile.Profile()
    if PROF: st["prof"].enable()
    adv(p)
P.advance = timed
try:
    P.plan()
except Exception as e:
    print("FAILED", e)
a = np.array(all_) * 1e3
print("steps", len(a), "median %.1f ms p99 %.1f max %.1f, > 20 ms: %d" % (np.median(a), np.percentile(a, 99), a.max(), (a > 20).sum()))
print("slow (t, ms):", slow[:40])
print("late tables", D.joint.late(), "reused", D.joint.reused())
if stats is not None: stats.stream = io.StringIO(); 
if stats is not None: stats.sort_stats("cumulative").print_stats(30); print(stats.stream.getvalue()[:7000])

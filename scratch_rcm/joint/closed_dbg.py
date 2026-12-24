# closed-loop online run on the simulated arms: error, the trace between t0 and t1 (measured tips, targets, waiting)
import sys, os, numpy as np
from nova2scots import config, synthesis, simrun, online
setup, task = sys.argv[1], sys.argv[2]
t0, t1 = float(sys.argv[3]), float(sys.argv[4])
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, task, ctrls); D.prepare(); p = D.start_plan()
P = D.planner; ilog = []; adv = P.advance
def advance(p):
    adv(p); ilog.append((len(P.trace) * 0.1, P.R["right"].i, P.R["left"].i, np.round(p["right"], 2).tolist(), dict(P._arrived)))
P.advance = advance
res = simrun.execute(cfg, p, ctrls, robot=os.environ.get("ROBOT", "sim"), task_name=task, online=D, log=lambda *x: None)
P = D.planner
print("error", D.error); print("stats", P.joint.stats, "late", D.joint.late())
print("events", [e for e in P.events if t0 - 3 <= e.get("t", 0) <= t1][:30])
for a in ("right", "left"):
    r = P.R[a]; print(a, "i", r.i, "/", len(r.wps), "wp", None if r.done else (r.wp.p.tolist(), r.wp.dwell, r.wp.sync, r.wp.after, r.wp.hold, r.wp.stroke, r.wp.leave), "dwelt", r.dwelt, "reached", r.reached)
for now, pos, roles, tg, mt, ms in [x for x in P.trace if t0 <= x[0] <= t1]:
    print(now, {a: np.round(pos[a], 2).tolist() for a in pos}, roles, {a: np.round(tg[a], 2).tolist() for a in tg}, mt, ms)
last = None
for t, ir, il, pr, arr in ilog:
    if (ir, il) != last and t0 <= t <= t1: print("idx", round(t, 1), ir, il, pr, arr)
    last = (ir, il)

# the online task's model run (no robot): trace between t0 and t1
import sys, numpy as np
from nova2scots import config, synthesis, online, coop
from nova2scots.routes import build_routes
setup, task, t0, t1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, task, ctrls); D.prepare()
coop.CoopPlanner.joint_shared = D.joint
routes, _ = build_routes(cfg, D.task, ctrls)
P = coop.CoopPlanner(cfg, D.task, ctrls, routes, lambda *x: None)
paths, rep = P.plan()
print("duration", rep["duration_s"], P.joint.stats)
for now, pos, roles, tg, mt, ms in [x for x in P.trace if t0 <= x[0] <= t1][::3]:
    print(now, {a: np.round(pos[a], 2).tolist() for a in pos}, roles, {a: np.round(tg[a], 1).tolist() for a in tg}, mt, ms)

# online run on the simulated arms, then: resyncs, model vs measured, events
import sys, numpy as np
sys.path.insert(0, "scripts")
from nova2scots import config, synthesis, simrun, online
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, task, ctrls); D.prepare(); p = D.start_plan()
import os
res = simrun.execute(cfg, p, ctrls, robot=os.environ.get("ROBOT", "sim"), task_name=task, online=D, log=lambda *x: None)
P = D.planner
print("error", D.error); print("steps", D.steps, "resyncs", P.resyncs, "late", D.joint.late())
print("events", [e for e in P.events if e["event"] in ("resync", "elect", "flip")][:40])
tr = P.trace; tl = dict((round(t, 2), x) for t, x in D.tips_log)
dev = []
for now, pos, roles, tg, mt, ms in tr:
    m = tl.get(round(now + 0.1, 2))
    if m: dev.append(max(np.abs(np.array(pos[a]) - m[a]).max() for a in m))
dev = np.array(dev); print("model-vs-measured mm: median %.2f p95 %.2f max %.2f" % (np.median(dev), np.percentile(dev, 95), dev.max()))
modes = {}
for r in res.log: modes[r["mode"]] = modes.get(r["mode"], 0) + 1
mod = np.mean([r["modified"] for r in res.log if r["decision"]]); print("modes", modes, "filter changed %.1f%%" % (100 * mod))
fails = {}
for r in res.log:
    for n in filter(None, r["failed"].split(",")): fails[n] = fails.get(n, 0) + 1
print("monitor failures (ticks)", fails)
t0, t1 = float(sys.argv[3]) if len(sys.argv) > 3 else -1, float(sys.argv[4]) if len(sys.argv) > 4 else 1e9
nom = np.load(f"scratch_rcm/joint/paths_{task}.npz")
for now, pos, roles, tg, mt, ms in [x for x in tr if t0 <= x[0] <= t1][::2]:
    k = int(round(now / 0.1)) + 1
    nm = {a: np.round(nom[f"{a}_p"][min(k, len(nom[f"{a}_p"]) - 1)], 1).tolist() for a in ("right", "left")}
    print(now, "online", {a: np.round(pos[a], 2).tolist() for a in pos}, "nominal", nm, roles, {a: np.round(tg[a], 1).tolist() for a in tg}, mt, ms)
for now, pos, roles, tg, mt, ms in []: print(now, {a: np.round(pos[a], 1).tolist() for a in pos}, roles, {a: np.round(tg[a], 1).tolist() for a in tg})

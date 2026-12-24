# first seconds of an online run on the fake controllers: measured tips vs SCOTS's model point, the inputs
import sys, numpy as np
from nova2scots import config, synthesis, simrun, online
setup, task, n = sys.argv[1], sys.argv[2], int(sys.argv[3])
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, task, ctrls, log=lambda *x: None); D.prepare(); p = D.start_plan()
orig = D.command; cnt = {"k": 0}
def cmd(now, tips):
    k0 = D._k; u = orig(now, tips)
    if D._k != k0:
        cnt["k"] += 1
        P = D.planner
        print(round(now, 2), {a: np.round(tips[a][0], 2).tolist() for a in tips}, "model", {a: np.round(P.p_now[a], 2).tolist() for a in tips} if P.p_now else None, "u", {a: np.round(u[a], 2).tolist() for a in u})
        if cnt["k"] >= n: raise SystemExit("debug stop")
    return u
D.command = cmd
from nova2scots import runtime
ot = runtime.Runtime.tick
def tick(self, now):
    r = ot(self, now)
    if now < 0.2:
        print("   tick", round(now, 2), [(x["arm"], x["mode"], x["failed"], np.round(x["u"], 2).tolist(), x["modified"]) for x in r])
    return r
runtime.Runtime.tick = tick
try:
    simrun.execute(cfg, p, ctrls, robot="fake", task_name=task, online=D, log=print)
except BaseException as e: print("stopped:", e)

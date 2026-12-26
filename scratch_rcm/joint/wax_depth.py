# closed-loop wax run (sim): how deep the measured tips go into the uncut wax's margin
import sys, os, numpy as np
from nova2scots import config, synthesis, simrun, online
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, task, ctrls); D.prepare(); p = D.start_plan()
P = D.planner; W = P.wax; m0 = dict(W["m"]); print("margins", m0, flush=True)
cuts = (0.0, 1.0, 2.0, 2.5, 3.0); cnt = {a: {c: 0 for c in cuts} for a in m0}; n = [0]; deep = []; noz = []; adv = P.advance
def advance(pp):
    adv(pp); n[0] += 1
    if n[0] % 2: return                     # (advance runs twice a step)
    for a in m0:
        for c in cuts:
            W["m"][a] = m0[a] - c
            h = int(P.wax_hit(a, pp[a])[0]); cnt[a][c] += h
            if h and c == 3.0 and a == W["knife"]:
                r = P.R[a]; deep.append((round(n[0] * 0.05, 1), r.i, np.round(pp[a], 2).tolist(), None if r.done else (np.round(r.wp.p, 1).tolist(), bool(r.wp.contact), r.wp.after), np.round(P.u_prev[a], 1).tolist()))
        W["m"][a] = m0[a]
        if a != W["knife"] and P.wax_hit(a, pp[a])[0]:
            r, rk = P.R[a], P.R[W["knife"]]
            noz.append((round(n[0] * 0.05, 1), np.round(pp[a], 2).tolist(), None if r.done else (np.round(r.wp.p, 1).tolist(), bool(r.wp.contact), getattr(r.wp, "piece", None)),
                        "knife", np.round(pp[W["knife"]], 1).tolist(), P.wax_state(), np.round(P.u_prev[a], 1).tolist()))
P.advance = advance
res = simrun.execute(cfg, p, ctrls, robot="sim", task_name=task, online=D, log=lambda *x: None)
print("error", D.error)
for a in m0: print(a, "steps with the tip more than c mm inside the margin band:", cnt[a])
last = -9
for d in deep:
    if d[0] - last > 0.35: print("deep", d)
    last = d[0]
last = -9
print("nozzle steps in the wax zone", len(noz))
for d in noz:
    if d[0] - last > 0.35: print("noz", d)
    last = d[0]

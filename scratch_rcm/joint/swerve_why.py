# why the knife leaves its line on wax slice 1: each step, the chosen pair of moves vs the best pair with the knife
# keeping its line (no x move): the table values (mx = worst table, sm = sum) and the nozzle's move in each
import sys, copy, numpy as np
from nova2scots import config, synthesis, coop, joint
from nova2scots.routes import build_routes
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t["coop"], field_stride=0, joint_gap_half=2, tie_direct=True)
routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None); J = P.joint; J.keep_all()
cap = {}
c0 = J.costs
def costs(goals, p, Ur, Ul, one=False, ex=None):
    r = c0(goals, p, Ur, Ul, one, ex)
    if len(Ur) > 1 or len(Ul) > 1: cap.update(mx=r[0], sm=r[1], Ur=Ur, Ul=Ul, goals={a: np.round(g, 1) for a, g in goals.items()}, p={a: p[a].copy() for a in p})
    return r
J.costs = costs
k0 = J.rel.pairs_ok
def pairs_ok(d, Ur, Ul):
    ok = k0(d, Ur, Ul)
    if len(Ur) > 1 or len(Ul) > 1: cap["ok"] = ok
    return ok
J.rel.pairs_ok = pairs_ok
class Done(Exception): pass
s0 = J._step; n = [0]; seen = [False]; tot = dict(steps=0, drift=0, tie=0, straight_better=0, straight_worse=0, straight_uncert=0)
def _step(P_, p, q, s, targets, waiting, wide):
    out = s0(P_, p, q, s, targets, waiting, wide)
    r = P.R["right"]
    on = (not r.done) and r.wp.contact and r.wp.piece == int(sys.argv[3])
    if on: seen[0] = True
    elif seen[0]: raise Done()
    if on and out is not None and "ok" in cap and cap["mx"].shape == cap["ok"].shape:
        mx, sm, ok, Ur, Ul = (cap[k] for k in ("mx", "sm", "ok", "Ur", "Ul"))
        ur, ul = out["right"][0], out["left"][0]
        ir = int(np.argmin(np.abs(Ur - ur).sum(1))); il = int(np.argmin(np.abs(Ul - ul).sum(1)))
        tot["steps"] += 1
        if abs(ur[0]) > 1e-9:
            tot["drift"] += 1
            us = ur.copy(); us[0] = 0.0; d = np.abs(Ur - us).sum(1); js = int(np.argmin(d))
            if d[js] > 1e-6: tag = "straight twin not in the knife's certified moves"; tot["straight_uncert"] += 1
            elif not ok[js, il]: tag = "straight twin NOT certified with this nozzle move (gap)"; tot["straight_uncert"] += 1
            else:
                a, b = (mx[ir, il], sm[ir, il]), (mx[js, il], sm[js, il])
                tag = f"straight twin tables {b[0]:.2f}/{b[1]:.2f} vs chosen {a[0]:.2f}/{a[1]:.2f}"
                tot["tie" if abs(a[0]-b[0]) < 1e-9 and abs(a[1]-b[1]) < 1e-9 else ("straight_better" if b < a else "straight_worse")] += 1
            n[0] += 1
            if n[0] <= 12 or n[0] % 15 == 0: print(f"knife {np.round(p['right'],1)} u {ur} | nozzle {np.round(p['left'],1)} u {ul} | prev knife u {P.u_prev['right']} | {tag}")
    return out
J._step = _step
try: P.plan()
except Done: pass
print(tot)

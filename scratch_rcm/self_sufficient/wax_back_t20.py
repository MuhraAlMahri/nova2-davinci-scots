import copy, sys, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("scratch_rcm/self_sufficient/C2/params_wax_back.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
T = float(sys.argv[1])
t = copy.deepcopy(cfg.tasks.wax_layers); t["coop"] = dict(t.coop, field_stride=0, max_s=T)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try: P.plan()
except Exception as e: print("stopped:", str(e)[:120])
for tr in P.trace[-12::3]:
    print(" t", tr[0], {a: tr[1][a] for a in tr[1]}, "targets", {a: np.round(tr[3][a]).tolist() for a in tr[3]}, "roles", tr[2])
p = {a: np.asarray(P.trace[-1][1][a], float) for a in ("right", "left")}
for a in ("right", "left"):
    w = P.R[a].wp
    print(a, "wp", P.R[a].i, w.p, "after", w.after, "wait_clear", w.wait_clear, "contact", w.contact, "wax_hit now", bool(P.wax_hit(a, p[a][None])[0]) if a=="right" else "")
k = p["right"]
print("wait spot", P.wait_spot("right", p))
tg = P.trace[-1][3]["right"]
c = P.candidates("right", k, P.q["right"], np.asarray(tg), P.R["right"].wp)
print("knife candidates", len(c), [np.round(x[0]).tolist() for x in c[:12]])
safe = P.ctrl["right"].safe_inputs(k + P.off["right"])
nxt = k + 0.1 * safe
wh = P.wax_hit("right", nxt)
print("safety inputs", len(safe), "of which into the uncut wax", int(wh.sum()), "; free:", [np.round(u).tolist() for u in safe[~wh][:12]])
print("u_prev", P.u_prev["right"], "u_age", P.u_age["right"])
c2 = P.candidates("right", k, P.q["right"], np.asarray(tg), P.R["right"].wp, no_reach=True)
print("no_reach candidates", len(c2), [np.round(x[0]).tolist() for x in c2[:12]])
# step through the filters by hand
safe = P.ctrl["right"].safe_inputs(k + P.off["right"])
safe = safe[np.all(np.abs(safe) <= 30 + 1e-9, axis=1) & (np.linalg.norm(safe, axis=1) <= 30 + 1e-9)]
clear = ~P.wax_hit("right", k + 0.1 * safe)
print("after the speed caps", len(safe), "clear of the wax", int(clear.sum()), [np.round(u).tolist() for u in safe[clear]])
for u in safe[clear][:6]:
    pn = np.round(k + 0.1 * u, 6); qn = P.arm["right"].ik(pn + P.off["right"], P.q["right"])
    print("  ", np.round(u).tolist(), "ik", qn is not None, "sing ok", None if qn is None else P.arm["right"].singularity_ok(qn))
cl = P.candidates("left", p["left"], P.q["left"], np.asarray(P.trace[-1][3]["left"]), P.R["left"].wp)
print("nozzle candidates", len(cl), [np.round(x[0]).tolist() for x in cl[:8]])
ck = c if c else c2
d = p["right"] - p["left"]
ok = P.rel.pairs_ok(d, [x[0] for x in ck], [x[0] for x in cl]) if cl else None
print("rel pairs ok:", None if ok is None else int(ok.sum()), "of", None if ok is None else ok.size)
best = []
for i, xr in enumerate(ck):
    for j, xl in enumerate(cl):
        if ok is not None and ok[i, j]:
            tp, sh = P.margins({"right": xr[1], "left": xl[1]}, {"right": xr[3], "left": xl[3]}, {"right": xr[0], "left": xl[0]})
            sm = P.stop_margin(xr[1], xl[1], xr[0], xl[0])
            best.append((min(tp, sh, sm), xr[0].tolist(), xl[0].tolist(), round(tp, 1), round(sh, 1), round(sm, 1)))
best.sort(reverse=True)
print("best certified pairs (margin, u_knife, u_nozzle, tip, shafts, stop):", best[:4])

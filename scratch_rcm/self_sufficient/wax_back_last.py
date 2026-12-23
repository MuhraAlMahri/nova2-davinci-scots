import copy, sys, numpy as np
from nova2scots import config, synthesis, coop, routes, tools
cfg = config.for_task(config.load_setup("scratch_rcm/self_sufficient/C2/params_wax_back.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
T = float(sys.argv[1])
t = copy.deepcopy(cfg.tasks.wax_layers); t["coop"] = dict(t.coop, field_stride=2, max_s=T)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try: P.plan()
except Exception as e: print("stopped:", str(e)[:140])
tr = P.trace[-1]; p = {a: np.asarray(tr[1][a], float) for a in ("right", "left")}
print("t", tr[0], "knife", p["right"], "->", tr[3]["right"], "| nozzle", p["left"], "->", tr[3]["left"], "roles", tr[2])
wk, wl = P.R["right"].wp, P.R["left"].wp
print("knife wp", P.R["right"].i, wk.p, "straight", wk.straight, "| nozzle wp", P.R["left"].i, wl.p, "trail lim", P.trail_limit("left", p))
ck = P.candidates("right", p["right"], P.q["right"], np.asarray(tr[3]["right"]), wk)
cl = P.candidates("left", p["left"], P.q["left"], np.asarray(tr[3]["left"]), wl)
print("knife cands", [np.round(x[0]).tolist() for x in ck[:8]]); print("nozzle cands", [np.round(x[0]).tolist() for x in cl[:8]])
d = p["right"] - p["left"]
ok = P.rel.pairs_ok(d, [x[0] for x in ck], [x[0] for x in cl])
print("rel ok", int(ok.sum()), "of", ok.size, "in domain", bool(P.rel.in_domain(d)), "d", d)
for i, xr in enumerate(ck[:6]):
    for j, xl in enumerate(cl[:3]):
        tp, sh = P.margins({"right": xr[1], "left": xl[1]}, {"right": xr[3], "left": xl[3]}, {"right": xr[0], "left": xl[0]})
        print("  k", np.round(xr[0]).tolist(), "n", np.round(xl[0]).tolist(), "rel", bool(ok[i, j]), "tip %.1f sh %.1f stop %.1f gap %.1f" % (
            tp, sh, P.stop_margin(xr[1], xl[1], xr[0], xl[0]), tools.gap(cfg, xr[1], xl[1])))
print("u_prev knife", P.u_prev["right"], "age", P.u_age["right"])
P.u_prev["right"] = np.zeros(3); P.u_age["right"] = 99
k = p["right"]; tg = wk.p
ck = P.candidates("right", k, P.q["right"], tg, wk)
print("from rest, knife cands to its start", [np.round(x[0]).tolist() for x in ck[:10]])
safe = P.ctrl["right"].safe_inputs(k + P.off["right"])
print("safety: hold certified", bool(np.any(np.all(np.abs(safe) < 1e-9, axis=1))), "; (0,-10,0) certified", bool(np.any(np.all(np.isclose(safe, [0, -10, 0]), axis=1))))
x = k + np.array([0, -1.0, 0])
s2 = P.ctrl["right"].safe_inputs(x + P.off["right"])
print("at the start: n safe inputs", len(s2), "hold certified", bool(np.any(np.all(np.abs(s2) < 1e-9, axis=1))),
      "the slice direction (0,30,0) certified", bool(np.any(np.all(np.isclose(s2, [0, 30, 0]), axis=1))), "(0,10,0)", bool(np.any(np.all(np.isclose(s2, [0, 10, 0]), axis=1))))

import copy, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.tube_cut)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try: P.plan()
except Exception as e: print("stop", str(e)[:200])
for tt, pos, roles, tg, mt, ms in P.trace[-120::10]:
    print(tt, "knife", np.round(pos["right"], 1).tolist(), "->", np.round(tg["right"]).tolist(), "| grip", np.round(pos["left"]).tolist(), "->", np.round(tg["left"]).tolist(), mt, ms, roles)
for a in ("right", "left"):
    R = P.R[a]; print(a, "wp", R.i, np.round(R.wp.p).tolist(), "contact", R.wp.contact, "stroke", R.wp.stroke, "hold", R.wp.hold, "leave", R.wp.leave, "dwelt", R.dwelt)
p = {a: np.asarray(P.trace[-1][1][a], float) for a in ("right", "left")}
print("sup", P.sup)
k = p["right"]; safe = P.ctrl["right"].safe_inputs(k + P.off["right"])
print("knife certified inputs:", len(safe), [u.tolist() for u in safe if abs(u[0]) < 1e-9 and abs(u[2]) < 1e-9])
c = P.candidates("right", k, P.q["right"], P.R["right"].wp.p, P.R["right"].wp)
print("knife candidates:", [np.round(x[0]).tolist() for x in c[:10]])
print("events", P.events[-6:])
from nova2scots import tools
print("left wp", P.R["left"].i, P.R["left"].wp.p, P.R["left"].wp.jaw, P.R["left"].wp.leave, "right wp", P.R["right"].i, P.R["right"].wp.stroke); w = next(x for x in P.R["left"].wps if x.leave is not None)
print("clear_to_leave", P.clear_to_leave("left", p, w))
step_k = P.R["right"].wp.p - p["right"]; L = np.linalg.norm(step_k)
print("knife_blocked", P.knife_blocked("right", "left", p, step_k / L))
ahead = p["right"] + step_k * min(1.0, P.R["right"].wp.step / L)
print("gap now", tools.gap(cfg, p["right"], p["left"]), "gap ahead", tools.gap(cfg, ahead, p["left"]), "need", P.tool_need(float(P.c.u_max)))
nxt = np.asarray(w.leave[2], float)
print("gap knife-now to gripper's next hold", tools.gap(cfg, p["right"], nxt), "in_domain", P.rel.in_domain(p["right"] - nxt))
g = p["left"]
Ug = np.asarray(P.ctrl["left"].safe_inputs(g + P.off["left"]), float)
print("gripper certified inputs", len(Ug))
d = p["right"] - p["left"]
ok = P.rel.pairs_ok(d, np.zeros((1, 3)), Ug)[0]
print("with the knife still, relative-certified gripper inputs:", [u.tolist() for u in Ug[ok]][:30])
cg = P.candidates("left", g, P.q["left"], np.array([294., 50., 85.]), P.R["left"].wp)
print("gripper candidates", [np.round(x[0]).tolist() for x in cg])
for x in cg:
    s_ = {"right": P.shaft("right", P.q["right"]), "left": x[3]}
    print("  ", np.round(x[0]).tolist(), "margins", [round(v, 1) for v in P.margins({"right": p["right"], "left": x[1]}, s_, {"right": np.zeros(3), "left": x[0]})], "stop", round(P.stop_margin(p["right"], x[1], np.zeros(3), x[0]), 1))
Uk = np.asarray(P.ctrl["right"].safe_inputs(p["right"] + P.off["right"]), float)
okall = P.rel.pairs_ok(d, Uk, Ug)
print("all certified pairs at d:", int(okall.sum()), "of", okall.size, "; d =", d.tolist(), "allowed rel inputs:", int(P.rel.allowed_at(d).sum()))
ii = np.argwhere(okall)[:8]
print([(Uk[i].tolist(), Ug[j].tolist()) for i, j in ii])

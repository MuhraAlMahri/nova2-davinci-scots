"""At the stall: every gripper candidate (with the knife standing still), its field value and the pair checks."""
import copy, numpy as np
from nova2scots import config, synthesis, coop, routes, tools
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.tube_cut)
t.grasp.hop["corners"] = False
t["coop"] = dict(t.coop, field_stride=2)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try:
    P.plan()
except Exception as e:
    print("FAILED", str(e)[:160])
p, s, q = P.p_now, P.s_now, P.q
g, k = p["left"], p["right"]
target = P.R["left"].target(g)
c = P.candidates("left", g, q["left"], target, P.R["left"].wp)
print("gripper", g, "target", target, "field at gripper", P.fields["left"].value(g[None])[0])
print("now: tools.gap", round(tools.gap(cfg, k, g), 1), "margins (tip, shaft)", [round(x, 1) for x in P.margins(p, s)],
      "monitor margin (still)", round(P.monitor_margin(k, g, np.zeros(3), np.zeros(3)), 1))
hold_k = (np.zeros(3), k.copy(), q["right"], s["right"])
d = k - g
ok = P.rel.pairs_ok(d, [np.zeros(3)], [x[0] for x in c])
for i, x in enumerate(c):
    u, pn, qn, sn = x
    tp, sh = P.margins({"right": k, "left": pn}, {"right": s["right"], "left": sn})
    mm = P.monitor_margin(k, pn, np.zeros(3), u)
    print(f"  u {np.round(u,0).tolist()!s:22s} field {P.rank_of('left', pn, target):7.1f}  rel_ok {bool(ok[0, i])!s:5s} tip {tp:5.1f} shaft {sh:5.1f} monitor {mm:5.1f}")

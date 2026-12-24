# at a given state of the tube's knife (standing) and gripper: each certified gripper move, pairs_ok, gap1 value
import sys, numpy as np
from nova2scots import config, synthesis, online, coop, joint
from nova2scots.routes import build_routes
setup, task = sys.argv[1], sys.argv[2]
pr, pl = np.array(eval(sys.argv[3])), np.array(eval(sys.argv[4]))
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, task, ctrls); D.prepare(); J = D.joint
goal_l = np.array([294.0, 50.0, 85.0]); goal_r = np.array(eval(sys.argv[5])) if len(sys.argv) > 5 else pr
P = D.planner
Ul = ctrls["left"].safe_inputs(pl + P.off["left"]); Ul = Ul[np.all(np.abs(Ul) <= 7.5 + 1e-9, 1) & (np.linalg.norm(Ul, axis=1) <= 8 + 1e-9)]
Ur = np.zeros((1, 3))
ok = P.rel.pairs_ok(pr - pl, Ur, Ul)[0]
ds, d = goal_r - goal_l, pr - pl
print("gap1 here", J.gap1.here(ds, d), "gap here", J.gap.here(ds, d), "own_left here", J.own["left"].here(goal_l + P.off["left"], pl + P.off["left"]))
vg = J.gap1.value(ds, d, -Ul); vo = J.own["left"].value(goal_l + P.off["left"], pl + P.off["left"], Ul)
o = np.argsort(np.maximum(vg, vo))
for i in o[:25]:
    print(Ul[i], "ok" if ok[i] else "--", "gap1 %.1f own %.1f" % (vg[i], vo[i]))
print("certified pairs", ok.sum(), "of", len(Ul))

# robust (disturbance) reach vs nominal: how many cells are won, how long a table takes
import copy, sys, time, numpy as np
from nova2scots import config, synthesis, coop, joint, relative
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t.get("coop") or {}, pairs="joint", field_strides=[0])
from nova2scots.routes import build_routes
routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None)
goals = {a: P.R[a].wps[0].p for a in ("right", "left")}
ds = goals["right"] - goals["left"]
for w, h in [(0, 1), (4, 1), (4, 2), (4, 3), (2, 2)]:
    J = joint.JointReach(cfg, P.rel, ctrls, P.off, T=0.7, log=lambda *x: None, w=w, half=h)
    out = []
    for name, G, goal in [("gap", J.gap, ds), ("gap1", J.gap1, ds), ("own_r", J.own["right"], goals["right"] + P.off["right"]),
                          ("own_l", J.own["left"], goals["left"] + P.off["left"])]:
        t0 = time.time(); L = G.levels(goal); dt = time.time() - t0
        dom = (~G.avoid).sum()
        won = (L < joint.INF).sum()
        out.append(f"{name} won {won/dom*100:.1f}% max {L[L<joint.INF].max() if won else -1} {dt:.1f}s")
    print(f"w {w} half {h}:", " | ".join(out), flush=True)

# tube_cut on the model (no robot) with the online defaults: duration, steps in the solid silicone, a coarse trace
import sys, os, copy, numpy as np
from nova2scots import config, synthesis, coop
from nova2scots.routes import build_routes
setup, task = sys.argv[1], sys.argv[2]
import os
cfg = config.load_setup(setup)
if os.environ.get("TOOL_TIP_ERROR"): cfg.tasks[task]["tool_tip_error"] = float(os.environ["TOOL_TIP_ERROR"])   # 15 mm gap: 5.5
cfg = config.for_task(cfg, task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, os.environ.get("BACKEND", "auto"), log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t["coop"], field_stride=0, joint_gap_half=2, target_tol=0.5, tie_direct="cut", **{k: (v == "1") if v in ("0", "1") else float(v) for k, v in (x.split("=") for x in sys.argv[3:] if "=" in x)})
routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, print); P.joint.keep_all()
adv = P.advance; log = []; n = [0]
def advance(p):
    adv(p); n[0] += 1; k = P.blk["knife"]; r = P.R[k]
    for a in ("right", "left"):
        if P.blk_hit(a, p[a])[0] and (not log or log[-1][1] != a or n[0] - log[-1][0] > 20):
            log.append((n[0], a, np.round(p[a], 2).tolist(), "i", P.R[a].i, "state", P.blk_state(), "prog", dict(P.blk["prog"])))
P.advance = advance
try:
    paths, rep = P.plan(); print("duration", rep["duration_s"], rep.get("block_keepout"), "elected", len(rep["leaders_elected"]))
except Exception as ex:
    print("FAILED", ex)
for x in log[:25]: print("IN", x)
print("legs", P.blk["legs"], "box", P.blk["lo"], P.blk["hi"])
for now, pos, roles, tg, mt, ms in P.trace[::int(sys.argv[3]) if len(sys.argv) > 3 and "=" not in sys.argv[3] else 30][:0]:
    print(now, {a: np.round(pos[a], 1).tolist() for a in pos}, roles, {a: np.round(tg[a], 1).tolist() for a in tg}, P.R["right"].i if False else "")
print(P.joint.stats, "masks", sorted(k[1] for k in P.joint.masks))
if getattr(P, "chains", None) is not None:      # the instruments' real clearances along the run (chains.py)
    R_ = np.array([x[1]["right"] for x in P.trace]); L_ = np.array([x[1]["left"] for x in P.trace])
    g = P.chains.pair_gap(R_, L_); i = int(g.argmin())
    print("instruments apart: min %.1f mm (limit %.1f) at t %.1f" % (g[i], P.chains.tool_min, P.trace[i][0]))
    for a, X in (("right", R_), ("left", L_)):
        s_, w_ = P.chains.obstacle_gap(a, X)
        print(a, "to the setup: min %.1f mm (limit %.1f); wrist+shaft to the block / tube: min %.1f mm" % (s_.min(), P.chains.setup_min, w_.min()))
if os.environ.get("TRACE"):                     # (regrasp check) both tips every TRACE seconds, and who holds
    last = -1e9
    for x in P.trace:
        if x[0] - last >= float(os.environ["TRACE"]):
            last = x[0]; print("t %5.1f  knife %s  gripper %s" % (x[0], np.round(x[1]["right"], 1).tolist(), np.round(x[1]["left"], 1).tolist()))
    print("rise events:", [(e["t"], e["at"]) for e in P.events if e.get("event") == "rise"][::5])

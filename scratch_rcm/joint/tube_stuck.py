# tube_cut on the model with coop.tie_direct: the trace before it gets stuck
import sys, copy, numpy as np
from nova2scots import config, synthesis, coop
from nova2scots.routes import build_routes
setup, task, td = sys.argv[1], sys.argv[2], sys.argv[3] == "1"
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t["coop"], field_stride=0, joint_gap_half=2, target_tol=0.5, tie_direct=td)
routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None); P.joint.keep_all()
J = P.joint; cap = {}; c0 = J.costs; k0 = J.rel.pairs_ok; s0 = J._step
def costs(goals, p, Ur, Ul, one=False, ex=None):
    r = c0(goals, p, Ur, Ul, one, ex)
    if len(Ur) > 1 or len(Ul) > 1: cap.update(mx=r[0], sm=r[1], Ur=Ur, Ul=Ul, here=r[2], one=one, goals={k: np.round(v, 1) for k, v in goals.items()})
    else: cap["here0"] = r[2]
    return r
def pairs_ok(d, Ur, Ul):
    ok = k0(d, Ur, Ul); cap["ok"] = ok; return ok
def _step(P_, p, q, s, targets, waiting, wide):
    out = s0(P_, p, q, s, targets, waiting, wide)
    cap["last"] = dict(cap, out=None if out is None else {a: out[a][0] for a in out}, waiting=dict(waiting), wide=wide, p={a: p[a].copy() for a in p})
    return out
J.costs, J.rel.pairs_ok, J._step = costs, pairs_ok, _step
try:
    paths, rep = P.plan(); print("duration", rep["duration_s"]); t1 = 81.0
except Exception as ex:
    print("FAILED", ex); t1 = 1e9
tr = [x for x in P.trace if 62 <= x[0] <= t1]
for now, pos, roles, tg, mt, ms in tr[::10] + tr[-3:]:
    print(now, {a: np.round(pos[a], 1).tolist() for a in pos}, roles, {a: np.round(tg[a], 1).tolist() for a in tg}, mt, ms)
print(P.joint.stats)

L = cap["last"]; mx, sm, ok, Ur, Ul = (L[k] for k in ("mx", "sm", "ok", "Ur", "Ul"))
print("wide", L["wide"], "waiting", L["waiting"], "one", L["one"], "goals", L["goals"], "here", L.get("here0"), "out", L["out"])
print("knife moves", len(Ur), "gripper moves", len(Ul), "certified pairs", int(ok.sum()), "of", ok.size)
print("knife moves:", Ur.tolist()[:40])
for i in range(len(Ur)):
    j = np.where(ok[i])[0]
    if len(j): print("  knife u", Ur[i], "ok with", len(j), "gripper moves; worst-table", mx[i, j].min(), "sum", round(float(sm[i, j].min()), 2), "dist", round(float(np.linalg.norm(L["goals"]["right"] - (L["p"]["right"] + 0.1 * Ur[i]))), 3))

# 16 mm held-down tube: each arm's target point, holding, and the last roles when the plan gets stuck
import numpy as np, copy, sys
from nova2scots import config, synthesis, coop
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_wide.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks["tube_cut"]); t["coop"] = dict(t["coop"], field_stride=0, joint_gap_half=2, target_tol=0.5, tie_direct="cut")
routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None); P.joint.keep_all()
try:
    P.plan()
except Exception as ex:
    print("FAILED", ex)
p = P.trace[-1][1]
for a in ("right", "left"):
    r = P.R[a]; w = r.wp
    print(a, "i", r.i, "/", len(r.wps), "wp", w.p.tolist(), "stroke", w.stroke, "hold", w.hold, "after", w.after, "mark", w.mark,
          "contact", w.contact, "at_wp", P.at_wp(a, p), "holding", P.holding(a, p), "dwelt", r.dwelt, "reached", sorted(r.reached) if hasattr(r, "reached") else None)
for x in P.trace[-6:]:
    print(x[0], {a: np.round(x[1][a], 2).tolist() for a in x[1]}, x[2])
print("blk state", P.blk_state(), dict(P.blk["prog"]))
# the knife's own moves at the stuck pose, and the ranking terms
p = {a: np.asarray(P.trace[-1][1][a], float) for a in ("right", "left")}
P.p_now = p
k = "right"; w = P.R[k].wp
safe = P.ctrl[k].safe_inputs(p[k] + P.off[k])
print("own safe inputs", len(safe), "down ones", int((safe[:, 2] < 0).sum()))
U = P.joint.arm_moves(P, k, p, w.p, w, False)
print("after task rules", len(U), "down", int((U[:, 2] < 0).sum()))
nxt = p[k] + P.dt * safe
print("blk_hit of down moves", int(P.blk_hit(k, nxt[safe[:, 2] < 0]).sum()), "of", int((safe[:, 2] < 0).sum()))
ex = P.solid_avoid(k)
own = P.joint.own[k]
print("own here", own.here(w.p + P.off[k], p[k] + P.off[k], ex))
vr = own.value(w.p + P.off[k], p[k] + P.off[k], U, ex)
for u, v in sorted(zip(U.tolist(), vr.tolist()), key=lambda x: x[1])[:8]:
    print("u", u, "own value", v)
Ul = np.zeros((1, 3))
d = p["right"] - p["left"]
ok = P.joint.rel.pairs_ok(d, U, Ul)[:, 0]
print("pairs ok with the gripper still:", int(ok.sum()), "of", len(U), "down ok", int(ok[U[:, 2] < 0].sum()))
print("rel cell of d", d, "certified", P.joint.rel.in_domain(d))
for dz in (-2.5, -5.0, -7.5):
    dd = d + np.array([1.5, -1.25, dz])
    print("d at the start", dz, P.joint.rel.in_domain(dd))
G1 = P.joint.gap1; G = P.joint.gap
print("gap1 avoid here", G1.avoid[G1.cell(d)] if G1.cell(d) is not None else None)
for x in P.trace[-4:]:
    print("t", x[0], "targets", {a: np.round(x[3][a], 2).tolist() for a in x[3]}, "rest", x[4:])
q = {a: None for a in ("right", "left")}
import inspect
print(inspect.signature(P.joint._step))
waiting = {"right": False, "left": True}
tg = {a: P.trace[-1][3][a] for a in ("right", "left")}
try:
    out = P.joint._step(P, p, P.q, P.s_now, tg, waiting, False)
    print("step out", None if out is None else {a: np.round(out[a][0], 2).tolist() for a in out})
except Exception as ex:
    import traceback; traceback.print_exc()
goals = {"right": np.asarray(tg["right"], float), "left": P.stand_point("left", p)}
one = True
ex2 = {a: P.solid_avoid(a) for a in ("right", "left")}
mx, sm, here = P.joint.costs(goals, p, U, Ul, one, ex2)
print("here (gap, mid, own R, own L)", here)
terms_names = "gap/own"
idx = np.argsort(mx[:, 0])
for i in list(idx[:6]) + [j for j in range(len(U)) if U[j, 2] < 0][:6]:
    print("u", U[i].tolist(), "mx", mx[i, 0], "sum", sm[i, 0])
G1 = P.joint.gap1
dg = goals["right"] - goals["left"]
print("target d", dg, "avoid", None if G1.cell(dg) is None else bool(G1.avoid[G1.cell(dg)]))
for dz in np.arange(0.0, -10.1, -2.5):
    dd = d + np.array([0, 0, dz]); c_ = G1.cell(dd)
    print("d", dd, "gap1 avoid", None if c_ is None else bool(G1.avoid[c_]), "here", G1.here(dg, dd))
dn = U[:, 2] < 0
vr_all = own.value(w.p + P.off[k], p[k] + P.off[k], U, ex2.get("right"))
print("own R value of down moves", sorted(set(np.asarray(vr_all)[dn].tolist()))[:5], "mask", None if ex2.get("right") is None else ex2["right"][0])
vg = G1.value(dg, d, U * 1.0) if False else None
print("--- own R table values around the knife (target cut B start)")
best = []
for dx in np.arange(-5, 15.1, 2.5):
    for dy in np.arange(-7.5, 7.6, 2.5):
        for dz in np.arange(0, 15.1, 2.5):
            x = p[k] + np.array([dx, dy, dz])
            v = own.here(w.p + P.off[k], x + P.off[k], ex2.get("right"))
            best.append((v, dx, dy, dz, bool(P.blk_hit(k, x)[0])))
best.sort()
for b in best[:12]: print(b)
print("--- the own grid cells under the knife: which mask is solid")
G = P.joint.own["right"]
base = P.blk_avoid("right"); ch = P.chain_avoid("right")
for dz in (0.0, -2.5, -5.0):
    X = p["right"] + np.array([0, 0, dz]) + P.off["right"]
    c = tuple(np.rint((X - G.lb) / G.eta).astype(int))
    xc = G.lb + np.array(c) * G.eta - P.off["right"]
    print("dz", dz, "cell centre (world)", np.round(xc, 2).tolist(), "blk", bool(base[1][c]), "chain", bool(ch[1][c]),
          "blk_hit exact", bool(P.blk_hit("right", xc)[0]), "shrunk", bool(P.blk_hit("right", xc, 0.5 * float(np.atleast_1d(G.eta)[0]))[0]))
print("--- relative controller: certified d = knife - gripper near the end of cut A (x -12, z -18) and of cut B (x +12)")
for dx in (-16.0, -12.0, -8.0, 12.0):
    print("dx %g:" % dx, " ".join("dy%+g:%s%s" % (dy, "#" if P.joint.rel.in_domain(np.array([dx, dy, -18.0])) else ".",
          "" if G1.cell(np.array([dx, dy, -18.0])) is None or not G1.avoid[G1.cell(np.array([dx, dy, -18.0]))] else "a") for dy in np.arange(-6.0, 30.1, 2.0)))

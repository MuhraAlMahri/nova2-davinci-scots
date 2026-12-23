"""Plan wax_layers with knife_back: planner (no way-back points); show where the two tools stall."""
import copy, sys, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("scratch_rcm/self_sufficient/C2/params_wax_back.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
stride = int(sys.argv[1]); max_s = float(sys.argv[2])
t = copy.deepcopy(cfg.tasks.wax_layers)
t.layers["knife_back"] = "planner"
t["coop"] = dict(t.coop, field_stride=stride, max_s=max_s, **dict(a.split("=") for a in sys.argv[3:]))
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try:
    paths, rep = P.plan(); print("OK", rep["duration_s"])
except Exception as e:
    print("FAILED", str(e)[:300])
tr = P.trace
last_move = max(i for i in range(1, len(tr)) if any(not np.allclose(tr[i][1][a], tr[i-1][1][a]) for a in ("right", "left")))
print("last move at", tr[last_move][0], "s; trace len", len(tr))
for i in list(range(max(0, last_move - 60), last_move + 1, 6)) + [len(tr) - 1]:
    tt, pos, roles, tg, mt, ms = tr[i]
    print(f"t {tt:6.1f} knife {np.round(pos['right']).tolist()} -> {np.round(tg['right']).tolist()} | nozzle {np.round(pos['left']).tolist()} -> {np.round(tg['left']).tolist()} | m_tip {mt} m_sh {ms} roles {roles}")
for a in ("right", "left"):
    w = P.R[a]
    print(a, "wp", w.i, "after", None if w.done else w.wp.after, "mark", None if w.done else w.wp.mark, "contact", None if w.done else w.wp.contact, "reached", sorted(w.reached)[-3:])
# --- diagnose the knife at its last position
p = {a: np.asarray(P.trace[-1][1][a], float) for a in ("right", "left")}
k = p["right"]
print("wax state", P.wax_state(), "knife wp", P.R["right"].wp.p, "piece", P.R["right"].wp.piece)
for d in ([0, -3, 0], [0, 0, -3], [0, -3, -3], [0, -1, -1], [0, -3, 3], [3, 0, 0], [-3, 0, 0]):
    x = k + np.array(d, float)
    print(" move", d, "wax_hit", bool(P.wax_hit("right", x[None])[0]), "in domain", bool(P.ctrl["right"].in_domain(x + P.off["right"])))
print(" at the knife now: wax_hit", bool(P.wax_hit("right", k[None])[0]))
q = P.q
safe = P.ctrl["right"].safe_inputs(k + P.off["right"])
print(" certified inputs at the knife:", len(safe), np.round(safe[:12]).tolist())
# --- the knife's candidates there and the pair check with the nozzle holding
qk = P.q["right"]; wp = P.R["right"].wp
cand = P.candidates("right", k, qk, wp.p, wp)
print(" knife candidates:", len(cand), [np.round(c_[0]).tolist() for c_ in cand[:10]])
nl = p["left"]
d = k - nl
ok = P.rel.pairs_ok(d, [c_[0] for c_ in cand], [np.zeros(3)])
print(" rel certifies (nozzle holding):", ok[:, 0].astype(int).tolist()[:10], "d", d.tolist(), "in domain", bool(P.rel.in_domain(d)))
for c_ in cand[:6]:
    tp, sh = P.margins({"right": c_[1], "left": nl}, {"right": c_[3], "left": P.shaft("left", P.q["left"])}, {"right": c_[0], "left": np.zeros(3)})
    print("  u", np.round(c_[0]).tolist(), "margins tip %.1f shafts %.1f stop %.1f" % (tp, sh, P.stop_margin(c_[1], nl, c_[0], np.zeros(3))))

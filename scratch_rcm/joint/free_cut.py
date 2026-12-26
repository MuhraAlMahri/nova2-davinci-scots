# coop.free_cut on the model (no robot): duration, steps in the uncut wax, how far the knife leaves the straight cut
import sys, copy, time, numpy as np
from nova2scots import config, synthesis, coop
from nova2scots.routes import build_routes
setup, task = sys.argv[1], sys.argv[2]
import os
cfg = config.load_setup(setup)
if os.environ.get("TOOL_TIP_ERROR"): cfg.tasks[task]["tool_tip_error"] = float(os.environ["TOOL_TIP_ERROR"])   # 15 mm gap: 5.5
cfg = config.for_task(cfg, task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t["coop"], field_stride=0, joint_gap_half=2, tie_direct="cut", **{k: float(v) if "." in v else int(v) for k, v in (x.split("=") for x in sys.argv[4:] if "=" in x)})
routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None); P.joint.keep_all()
adv = P.advance; dev = {}; vec = {}
trace = []
def advance(p):
    adv(p); r = P.R["right"]
    on = (not r.done) and r.wp.contact and r.wp.piece is not None
    trace.append(np.concatenate([p["right"], p["left"], [r.wp.piece if on else -1], r.seg_from if on else [0, 0, 0], r.wp.p if on else [0, 0, 0], [P.wax_state()[0]]]))
    if not r.done and r.wp.contact and r.wp.piece is not None:
        a, b = r.seg_from, r.wp.p; e = (b - a) / np.linalg.norm(b - a); d = p["right"] - a
        v = d - (d @ e) * e; n = float(np.linalg.norm(v))
        if n > dev.get(r.wp.piece, 0.0): dev[r.wp.piece] = n; vec[r.wp.piece] = (np.round(v, 1).tolist(), round(float(d @ e), 1), round(float(np.linalg.norm(b - a)), 1), np.round(p["left"], 1).tolist(), np.round(p["right"], 1).tolist())
P.advance = advance
t0 = time.time()
try:
    paths, rep = P.plan()
    print("duration", rep["duration_s"], "wax", rep.get("wax_solid"), "elected", len(rep["leaders_elected"]), P.joint.stats)
except Exception as ex:
    print("FAILED", ex, P.joint.stats)
print("wall", round(time.time() - t0), "s; own tables", {n: len(g.cache) for n, g in P.joint.grids().items()}, "masks", len(P.joint.masks))
T_ = np.array(trace); on_ = T_[:, 6] >= 0
print("knife z minus its slice line z while slicing: min %.2f median %.2f max %.2f" % tuple(f(T_[on_, 2] - T_[on_, 12]) for f in (np.min, np.median, np.max)))
print("knife off its straight cut, mm per piece:", {k: round(v, 2) for k, v in sorted(dev.items())})
for k in sorted(vec): print("piece", k, "off-line (x,y,z)", vec[k][0], "at", vec[k][1], "of", vec[k][2], "mm; nozzle", vec[k][3], "knife", vec[k][4])

if len(sys.argv) > 3:
    W = P.wax
    np.savez(sys.argv[3], trace=np.array(trace), C=W["C"], R=W["R"], ax=W["ax"], layers=np.array(W["layers"]), strips=np.array(W["strips"]), pieces=np.array(W["pieces"]))

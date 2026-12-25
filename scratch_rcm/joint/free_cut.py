# coop.free_cut on the model (no robot): duration, steps in the uncut wax, how far the knife leaves the straight cut
import sys, copy, time, numpy as np
from nova2scots import config, synthesis, coop
from nova2scots.routes import build_routes
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t["coop"], field_stride=0, joint_gap_half=2)
routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None); P.joint.keep_all()
adv = P.advance; dev = {}; vec = {}
def advance(p):
    adv(p); r = P.R["right"]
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
print("knife off its straight cut, mm per piece:", {k: round(v, 2) for k, v in sorted(dev.items())})
for k in sorted(vec): print("piece", k, "off-line (x,y,z)", vec[k][0], "at", vec[k][1], "of", vec[k][2], "mm; nozzle", vec[k][3], "knife", vec[k][4])

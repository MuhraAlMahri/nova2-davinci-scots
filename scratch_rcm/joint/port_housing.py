# tube_cut (held down, regrasp): a knife port whose HOUSING keeps clear too (2026-12-30: with the c12 port the knife's
# housing hit the camera, 0.0 mm; the planner does not model the housings, the runtime monitor holds both arms).
# As close_search.py REGRASP=1, plus: along the knife's work (from its start, both cuts) every case of its housing (the
# camera, pole, plate, obstacles, the gripper's shaft at its hold) >= HOUS mm (the monitor: 10 + 1.6 + braking).
import sys, numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in A}
C = chm.Chains(cfg, A)
p0 = {"right": np.array([227.5, 224.6, 243.8]), "left": np.array([403.0, 134.3, 188.4])}
TOP, FLOOR = 82.0, 73.5
import os
NEED, YB = 11.5, 70.0
REGRASP, YS = bool(os.environ.get("REGRASP")), float(os.environ.get("YS", 98.0))
from nova2scots import housing as hsg
HOUS = float(os.environ.get("HOUS", 14.0))
def housing_min(port_w, pts, S, Bk):
    Am = A["right"]; piv = Am.pivot
    piv.port = p0["right"] + off["right"]
    q = Am.ik(pts[0] + off["right"], Am.q_start)
    if q is None: return None
    for s_ in np.linspace(0, 1, 25)[1:]:
        piv.port = (1 - s_) * p0["right"] + s_ * np.asarray(port_w, float) + off["right"]
        q = piv.ik(pts[0] + off["right"], q)
        if q is None: return None
    gl = {}
    for G in (S, Bk):
        qg = A["left"].ik(G + off["left"], A["left"].q_start)
        t_, e_ = A["left"].shaft(qg); gl[tuple(G)] = (t_ - off["left"], e_ - off["left"])
    worst, where = 1e9, None
    for p in pts:
        q = piv.ik(p + off["right"], q)
        if q is None or not Am.singularity_ok(q): return None
        t_, e_ = Am.shaft(q); sh_r = (t_ - off["right"], e_ - off["right"])
        G = S if p[1] >= YS else Bk
        for name, d in hsg.distances(cfg, {"right": sh_r, "left": gl[tuple(G)]}):
            if name.startswith("right housing") and d < worst:
                worst, where = d, (name, np.round(p).tolist())
    return worst, where
def line(a, b, step=4.0):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(1, int(np.linalg.norm(b - a) // step)); return [a + (b - a) * t for t in np.linspace(0, 1, n + 1)]
def reach(a, port_w, pts):
    Am = A[a]; piv = Am.pivot
    piv.port = p0[a] + off[a]
    q = Am.ik(pts[0] + off[a], Am.q_start)
    if q is None: return False
    for s in np.linspace(0, 1, 25)[1:]:
        piv.port = (1 - s) * p0[a] + s * np.asarray(port_w, float) + off[a]
        q = piv.ik(pts[0] + off[a], q)
        if q is None: return False
    for p in pts:
        q = piv.ik(p + off[a], q)
        if q is None or not Am.singularity_ok(q): return False
    return True
def pivot_reach(port_w, pts):
    """(2026-12-30, c16 stuck: cut B's start outside the knife's SCOTS domain) the knife path inside the pivot reach
    SCOTS is built with (rcm.reach_boxes: joint-3/5/conditioning limits, one connected motion), not only an IK"""
    import copy
    from nova2scots.geometry import build_arm_world
    c2 = copy.deepcopy(cfg); c2.rcm.arms.right.port = [float(v) for v in port_w]
    boxes = [b for b in build_arm_world(c2, "right").avoid if b.name == "pivot reach"]
    X = np.asarray(pts, float) + arm_offset(c2, "right")
    ok = not any(np.any(np.all((X >= b.lo) & (X <= b.hi), axis=1)) for b in boxes)
    print("   pivot reach", np.round(port_w, 1).tolist(), ok, flush=True); return ok
y = np.arange(46.0, 152.01, 2.0)
mid_k = np.array([294.0, 99.0, 76.0]); R0 = float(np.linalg.norm(p0["right"] - mid_k))
candR = [mid_k + rr * np.array([np.cos(np.radians(el)) * np.cos(np.radians(az)), np.cos(np.radians(el)) * np.sin(np.radians(az)), np.sin(np.radians(el))])
         for rr in (0.85 * R0, R0, 1.15 * R0) for az in range(-180, 180, 5) for el in range(30, 86, 5)]
C.port["left"] = p0["left"]
for D in [int(v) for v in (sys.argv[1].split(",") if len(sys.argv) > 1 else (8, 12, 18))]:
    r = D / 2.0
    zc = TOP - r - 3.0; lift = max(0.0, FLOOR - zc); zc += lift; axis = TOP + lift
    S = np.array([294.0, 50.0, axis + r - 1.0]); Bk = np.array([294.0, 148.0, axis + r - 1.0])
    for w in np.arange(float(os.environ.get("WMIN", r + 4.0)), r + float(os.environ.get("WMAX", 14)) + 0.01, 2.0):
        Ck = chm.Chains(cfg, A)
        Ck.add_block(np.array([294 - (w + 8), 40, 41]), np.array([294 + w + 8, 158, TOP]),
                     (np.array([294.0, 48, axis]), np.array([294.0, 150, axis]), r), "right")
        cA = np.c_[np.full_like(y, 294 - w), y, np.full_like(y, zc)]
        cB = np.c_[np.full_like(y, 294 + w), y, np.full_like(y, zc)]
        clear = []
        for pr in candR:
            Ck.port["right"] = pr
            s, wk = Ck.obstacle_gap("right", np.vstack([cA, cB]))
            if wk.min() >= 2.5 and s.min() >= 14.5:
                C.port["right"] = pr
                gA = float(C.pair_gap(cA, np.tile(S, (len(y), 1))).min())
                if REGRASP:   # (the regrasp: grip at the start for cut B y >= YS, at the backup point for y <= YS)
                    gB = min(float(C.pair_gap(cB[y >= YS], np.tile(S, (int((y >= YS).sum()), 1))).min()),
                             float(C.pair_gap(cB[y <= YS], np.tile(Bk, (int((y <= YS).sum()), 1))).min()))
                else:
                    gB = float(C.pair_gap(cB[y >= YB], np.tile(S, (int((y >= YB).sum()), 1))).min())
                clear.append((min(gA, gB), gA, gB, float(wk.min()), pr))
        clear.sort(key=lambda x: -x[0])
        kn = (line([250.0, 115, 115], [294 - w, 46, 95]) + line([294 - w, 46, 95], [294 - w, 46, zc]) + line([294 - w, 46, zc], [294 - w, 152, zc])
              + line([294 - w, 152, zc], [294 - w, 152, 95]) + line([294 - w, 152, 95], [294 + w, 152, 95])
              + line([294 + w, 152, 95], [294 + w, 152, zc]) + line([294 + w, 152, zc], [294 + w, 46, zc]))
        hit, best_h = None, None
        for sc, gA, gB, wk, pr in clear:
            if sc < NEED: break
            h = housing_min(pr, kn, S, Bk)
            if h is None: continue
            if best_h is None or h[0] > best_h[0]: best_h = (h[0], h[1], pr)
            if h[0] >= HOUS and pivot_reach(pr, kn): hit = (sc, gA, gB, wk, pr, h); break
        tag = "D %d w %.0f (cut %.0f mm from the side, z %.1f): knife ports clear %d" % (D, w, w - r, zc, len(clear))
        if hit is None:
            print(tag + ": none with the housing >= %g (best reachable housing %s)" % (HOUS, None if best_h is None else (round(best_h[0], 1), best_h[1], np.round(best_h[2], 1).tolist())), flush=True); continue
        sc, gA, gB, wk, pr, h = hit
        print(tag + ": WORKS tools cut A %.1f, cut B %.1f, knife shaft %.1f, housing %.1f (%s), knife port %s" % (gA, gB, wk, h[0], h[1], np.round(pr, 1).tolist()), flush=True)

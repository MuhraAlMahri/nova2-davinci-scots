# Rising hold (params_tube_cut_rise.yaml): how close to the tube can the cuts go? The gripper's end of cut B is the
# rise's; left: the knife's wrist+shaft clear of tube/block (>= 2.5) and the setup (>= 14.5) along both cuts, its work
# reachable singularity-safe, and the tools >= NEED on cut A (from the grip's end) and on cut B down to y YB with the
# grip down (the rise starts when they come within 15 mm). Finer knife-port grid: 3 distances, every 5 deg.
import sys, numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_rise.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in A}
C = chm.Chains(cfg, A)
p0 = {"right": np.array([227.5, 224.6, 243.8]), "left": np.array([403.0, 134.3, 188.4])}
TOP, FLOOR = 82.0, 73.5
import os
NEED, YB = 11.5, 70.0
REGRASP, YS = bool(os.environ.get("REGRASP")), float(os.environ.get("YS", 98.0))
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
y = np.arange(46.0, 152.01, 2.0)
mid_k = np.array([294.0, 99.0, 76.0]); R0 = float(np.linalg.norm(p0["right"] - mid_k))
candR = [mid_k + rr * np.array([np.cos(np.radians(el)) * np.cos(np.radians(az)), np.cos(np.radians(el)) * np.sin(np.radians(az)), np.sin(np.radians(el))])
         for rr in (0.85 * R0, R0, 1.15 * R0) for az in range(-180, 180, 5) for el in range(30, 86, 5)]
C.port["left"] = p0["left"]
for D in [int(v) for v in (sys.argv[1].split(",") if len(sys.argv) > 1 else (8, 12, 18))]:
    r = D / 2.0
    zc = TOP - r - 3.0; lift = max(0.0, FLOOR - zc); zc += lift; axis = TOP + lift
    S = np.array([294.0, 50.0, axis + r - 1.0]); Bk = np.array([294.0, 148.0, axis + r - 1.0])
    for w in np.arange(r + 4.0, r + float(os.environ.get("WMAX", 14)) + 0.01, 2.0):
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
        hit, tried = None, 0
        for sc, gA, gB, wk, pr in clear:
            if sc < NEED: break
            tried += 1
            if reach("right", pr, kn): hit = (sc, gA, gB, wk, pr); break
            if tried > 60: break
        tag = "D %d w %.0f (cut %.0f mm from the side, z %.1f): knife ports clear %d, best tools %.1f" % (D, w, w - r, zc, len(clear), clear[0][0] if clear else -99)
        if hit is None: print(tag + ": none reachable (tried %d)" % tried, flush=True); continue
        sc, gA, gB, wk, pr = hit
        print(tag + ": WORKS tools cut A %.1f, cut B to y %.0f %.1f, knife shaft %.1f, knife port %s" % (gA, YB, gB, wk, np.round(pr, 1).tolist()), flush=True)

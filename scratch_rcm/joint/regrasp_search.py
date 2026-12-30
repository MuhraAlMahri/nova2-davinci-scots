# Held-down tube_cut with ONE regrasp (user 2026-12-30: "when u get stuck during a hard crossover, you are allowed to
# change the gripper position to another backup point on the tube ... only once for the further side of the cut").
# Cut A (x 294 - w) back to front with the grip at the front S; cut B (x 294 + w) back to front with the grip at S
# down to y_s, then the knife stands at y_s while the gripper moves S -> backup Bk (back end), then the rest of cut B.
# Checks (geometry + IK, as held_search.py): knife wrist+shaft clear of tube/block >= 2.5, setup >= 14.5, tools >=
# 11.5 on every cut point with its grip, and along the gripper's hop (knife standing at y_s); both ports reachable.
import sys, numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_wide.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in A}
C = chm.Chains(cfg, A)
p0 = {"right": np.array([227.5, 224.6, 243.8]), "left": np.array([403.0, 134.3, 188.4])}
TOP, FLOOR, NEED = 82.0, 73.5, float(sys.argv[2]) if len(sys.argv) > 2 else 11.5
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
def sph(c, ref, az, el):
    r = np.linalg.norm(ref - c)
    return c + r * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
y = np.arange(46.0, 152.01, 2.0)
KW = [np.array(v, float) for v in ((0, 0, 0), (0, 0, 25), (0, 0, 50), (-20, 0, 40), (-40, 0, 40))]
BY = [float(v) for v in (60, 70, 80, 90, 100, 110, 120, 130, 140, 148)]
mid_k = np.array([294.0, 99.0, 76.0])
candR = [sph(mid_k, p0["right"], np.radians(az), np.radians(el)) for az in range(-180, 180, 10) for el in range(30, 86, 5)]
for D in [int(v) for v in (sys.argv[1].split(",") if len(sys.argv) > 1 else (8, 12, 16, 18))]:
    r = D / 2.0
    zc = TOP - r - 3.0; lift = max(0.0, FLOOR - zc); zc += lift; axis = TOP + lift
    S = np.array([294.0, 50.0, axis + r - 1.0])
    R0 = float(np.linalg.norm(p0["left"] - S))
    candL = [p0["left"]] + [S + rr * np.array([np.cos(np.radians(el)) * np.cos(np.radians(az)), np.cos(np.radians(el)) * np.sin(np.radians(az)), np.sin(np.radians(el))])
                            for rr in (0.75 * R0, R0, 1.25 * R0) for az in range(-180, 180, 10) for el in range(30, 86, 5)]
    BKS = [np.array([294.0, yb, axis + r - 1.0]) for yb in BY]
    HV = [(lz, dx) for lz in (30, 50, 70) for dx in (0, 25, 50)]      # hop: up lz, out +x dx (the gripper's side), over, down
    def hop_of(Bk, lz, dx):
        a, b = S + [dx, 0, lz], Bk + [dx, 0, lz]
        return line(S, S + [0, 0, 10]) + line(S + [0, 0, 10], a) + line(a, b) + line(b, Bk + [0, 0, 10]) + line(Bk + [0, 0, 10], Bk)
    HOP = [hop_of(Bk, *HV[0]) for Bk in BKS]
    okL = {}
    for p in candL:
        if not reach("left", p, line([333.0, 125.0, 125.0], S + [0, 0, 10]) + line(S + [0, 0, 10], S) + line(S, [294.0, 130.0, 155.0])): continue
        okL[tuple(p)] = [i for i, Bk in enumerate(BKS) if reach("left", p, line([333.0, 125.0, 125.0], S + [0, 0, 10]) + line(S + [0, 0, 10], S) + HOP[i] + line(Bk, [294.0, 130.0, 155.0]))]
    print("D %d: gripper ports %d, backup y reachable (count per y): %s" % (D, len(okL), [sum(i in v for v in okL.values()) for i in range(len(BY))]), flush=True)
    for w in np.arange(r + 4.0, r + 14.01, 2.0):
        Ck = chm.Chains(cfg, A)
        Ck.add_block(np.array([294 - (w + 8), 40, 41]), np.array([294 + w + 8, 158, TOP]),
                     (np.array([294.0, 48, axis]), np.array([294.0, 150, axis]), r), "right")
        cA = np.c_[np.full_like(y, 294 - w), y, np.full_like(y, zc)]
        cB = np.c_[np.full_like(y, 294 + w), y, np.full_like(y, zc)]
        goodR = []
        for pr in candR:
            Ck.port["right"] = pr
            s, wk = Ck.obstacle_gap("right", np.vstack([cA, cB]))
            if wk.min() >= 2.5 and s.min() >= 14.5: goodR.append((pr, float(wk.min())))
        # the knife's work (in at the far end, cut A, over, cut B): only ports it reaches singularity-safe
        kn = (line([250.0, 115, 115], [294 - w, 152, 95]) + line([294 - w, 152, 95], [294 - w, 152, zc]) + line([294 - w, 152, zc], [294 - w, 46, zc])
              + line([294 - w, 46, zc], [294 - w, 46, 100]) + line([294 - w, 46, 100], [294 + w, 152, 100])
              + line([294 + w, 152, 100], [294 + w, 152, zc]) + line([294 + w, 152, zc], [294 + w, 46, zc]))
        goodR = [(pr, wk) for pr, wk in goodR if reach("right", pr, kn)]
        best = None; diag = [-99, -99, -99]
        for pl, bis in okL.items():
            pl = np.array(pl); C.port["left"] = pl
            for pr, wk in goodR:
                C.port["right"] = pr
                gA = C.pair_gap(cA, np.tile(S, (len(y), 1))).min(); diag[0] = max(diag[0], gA)
                if gA < NEED: continue
                gBS = C.pair_gap(cB, np.tile(S, (len(y), 1)))      # cut B with the grip at the front
                for bi in bis:
                    Bk = BKS[bi]
                    gBB = C.pair_gap(cB, np.tile(Bk, (len(y), 1)))     # ... at the backup point
                    for j in range(len(y)):                            # switch at y[j]: y >= y[j] with S, y <= y[j] with Bk
                        d1 = min(gBS[j:].min(), gBB[:j + 1].min()); diag[1] = max(diag[1], d1)
                        if d1 < NEED or (best is not None and min(gA, d1) <= best[0]): continue
                        for kw in KW:                      # the knife during the hop: in the cut, or backed up out of it
                            K = cB[j] + kw
                            for hv in HV:
                                H = np.array(hop_of(Bk, *hv))
                                gH = C.pair_gap(np.tile(K, (len(H), 1)), H).min(); diag[2] = max(diag[2], min(d1, gH))
                                if gH < NEED: continue
                                sc = min(gA, d1, gH)
                                if best is None or sc > best[0]: best = (sc, pl, pr, wk, y[j], gA, gBS[j:].min(), gBB[:j + 1].min(), gH, Bk[1], kw, hv)
        tag = "D %d w %.0f (cut %.0f mm from the side, z %.1f): knife ports clear + reachable %d" % (D, w, w - r, zc, len(goodR))
        if best is None: print(tag + ": none (best cut A %.1f, cut B with a switch %.1f, + hop %.1f)" % tuple(diag), flush=True); continue
        sc, pl, pr, wk, ys, gA, g1, g2, gH, by, kw, hv = best
        print(tag + ": WORKS %.1f (cut A %.1f, B with front grip %.1f, B with back grip %.1f, hop %.1f) switch at y %.0f backup y %.0f knife during hop +%s hop up/out %s  knife shaft %.1f  ports L %s R %s"
              % (sc, gA, g1, g2, gH, ys, by, kw.astype(int).tolist(), hv, wk, np.round(pl, 1).tolist(), np.round(pr, 1).tolist()), flush=True)

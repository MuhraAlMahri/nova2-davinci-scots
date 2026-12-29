# Held-down tube_cut (no free end), tools 4 mm apart: search tube diameter D, cut distance w (from the tube's axis),
# and both ports for a layout where EVERY check holds at once along both cuts (y 46 - 152) - the knife's wrist + shaft
# clear of the tube and the block (>= 2.5 mm: the own table's chain mask wants > 2.17), its whole chain >= 14.5 mm
# from the setup, the tools >= 11.5 mm apart (the relative controller's 2.5 mm cells certified the 18 mm tube's cut
# ends at 11.6), and both arms reaching all their work singularity-safe. The tube half sunk where its cuts (3 mm
# under it) stay above the knife's floor (z 73.5), else raised to keep them there. Geometry + IK only.
import sys, itertools, numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_wide.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in A}
C = chm.Chains(cfg, A)
p0 = {"right": np.array([227.5, 224.6, 243.8]), "left": np.array([403.0, 134.3, 188.4])}     # the ports as rope_cut
TOP, FLOOR = 82.0, 73.5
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
def layout(D, w):
    r = D / 2.0
    zc = TOP - r - 3.0                                   # half sunk: axis at the block's top, cuts 3 mm under it
    lift = max(0.0, FLOOR - zc)
    zc += lift; axis = TOP + lift
    S = np.array([294.0, 50.0, axis + r - 1.0])
    return r, axis, zc, S
y = np.arange(46.0, 152.01, 2.0)
mid_k = np.array([294.0, 99.0, 76.0])
candR = [sph(mid_k, p0["right"], np.radians(az), np.radians(el)) for az in range(-180, 180, 10) for el in range(30, 86, 5)]
found = []
for D in [int(v) for v in (sys.argv[1:] or (8, 10, 12, 14, 16, 18))]:
    r, axis, zc, S = layout(D, 0)
    # (more gripper ports: three distances from the grip, every 10 deg; among them the ones straight behind it, over
    # the tube's line, whose shaft stays between the cuts)
    R0 = float(np.linalg.norm(p0["left"] - S))
    candL = [p0["left"]] + [S + rr * np.array([np.cos(np.radians(el)) * np.cos(np.radians(az)), np.cos(np.radians(el)) * np.sin(np.radians(az)), np.sin(np.radians(el))])
                            for rr in (0.75 * R0, R0, 1.25 * R0) for az in range(-180, 180, 10) for el in range(30, 86, 5)]
    grip = line([333.0, 125.0, 125.0], S + [0, 0, 10]) + line(S + [0, 0, 10], S) + line(S, [294.0, 130.0, 155.0])
    okL = [p for p in candL if reach("left", p, grip)]
    print("D %d: reachable gripper ports (rounded):" % D, [np.round(p).astype(int).tolist() for p in okL], flush=True)
    for w in np.arange(r + 4.0, r + 14.01, 2.0):
        Ck = chm.Chains(cfg, A)
        bx = 294 + w + 8.0                                  # the block 8 mm past each cut
        Ck.add_block(np.array([294 - (w + 8), 40, 41]), np.array([bx, 158, TOP]),
                     (np.array([294.0, 48, axis]), np.array([294.0, 150, axis]), r), "right")
        CUT = np.vstack([np.c_[np.full_like(y, x), y, np.full_like(y, zc)] for x in (294 - w, 294 + w)])
        goodR = []
        for pr in candR:
            Ck.port["right"] = pr
            s, wk = Ck.obstacle_gap("right", CUT)
            if wk.min() >= 2.5 and s.min() >= 14.5:
                goodR.append((pr, float(wk.min())))
        best = None
        for pl in okL:
            for pr, wk in goodR:
                C.port["left"], C.port["right"] = pl, pr
                g = float(C.pair_gap(CUT, np.tile(S, (len(CUT), 1))).min())
                if g >= 11.5 and (best is None or g > best[0]):
                    best = (g, pl, pr, wk)
        line_ = "D %d w %.0f (cut %.0f mm from the tube's side, z %.1f): gripper ports %d, knife ports clear of tube/block %d" % (D, w, w - r, zc, len(okL), len(goodR))
        if best is None:
            gb = -99
            for pl in okL:
                for pr, wk in goodR:
                    C.port["left"], C.port["right"] = pl, pr
                    gg = C.pair_gap(CUT, np.tile(S, (len(CUT), 1)))
                    if gg.min() > gb: gb, yb, arg = float(gg.min()), CUT[int(gg.argmin())], (pl, pr)
            print(line_ + ": no pair >= 11.5 (best %.1f, its closest point %s, ports %s / %s)" % (gb, yb.tolist(), np.round(arg[0]).tolist(), np.round(arg[1]).tolist()), flush=True); continue
        # the knife's work: in at the far end, both cuts toward the grip, out back along the cut
        kn = (line([250.0, 115, 115], [294 - w, 152, 95]) + line([294 - w, 152, 95], [294 - w, 152, zc]) + line([294 - w, 152, zc], [294 - w, 46, zc])
              + line([294 - w, 46, zc], [294 - w, 80, zc]) + line([294 - w, 80, zc], [294 - w, 80, 100]) + line([294 - w, 80, 100], [294 + w, 152, 100])
              + line([294 + w, 152, 100], [294 + w, 152, zc]) + line([294 + w, 152, zc], [294 + w, 46, zc]))
        # among the pairs >= 11.5, the first whose knife port the knife reaches
        pairs = []
        for pl in okL:
            for pr, wk in goodR:
                C.port["left"], C.port["right"] = pl, pr
                g = float(C.pair_gap(CUT, np.tile(S, (len(CUT), 1))).min())
                if g >= 11.5: pairs.append((g, wk, pl, pr))
        pairs.sort(key=lambda x: -min(x[0] - 11.5, 3 * (x[1] - 2.5)))
        hit = None; tried = set()
        for g, wk, pl, pr in pairs:
            kpr = tuple(np.round(pr, 1))
            if kpr in tried: continue
            tried.add(kpr)
            if reach("right", pr, kn):
                hit = (g, wk, pl, pr); break
            if len(tried) > 25: break
        if hit is None:
            print(line_ + ": %d pairs >= 11.5 but no knife port reachable" % len(pairs), flush=True); continue
        g, wk, pl, pr = hit
        print(line_ + ": WORKS  tools %.1f  knife shaft to tube/block %.1f  gripper port %s  knife port %s" % (g, wk, np.round(pl).tolist(), np.round(pr).tolist()), flush=True)
        found.append((D, w, g, wk, pl, pr))
        break                                               # the closest cut that works for this D
print("found", [(d, w, round(g, 1), round(k, 1)) for d, w, g, k, _, _ in found])

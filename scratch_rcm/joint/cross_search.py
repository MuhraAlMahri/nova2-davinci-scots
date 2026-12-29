# Held-down tube ACROSS (along x, user 2026-12-30: "see what you can do to make it work"): the gripper holds the tube's
# +x end (its own side: its shaft leans +x, away along the tube, off both cuts); the knife cuts both sides along x,
# from the far (-x) end to past the grip. Every check at once (as held_search.py): the knife's wrist + shaft clear
# of the tube and the block >= 2.5, its chain >= 14.5 from the setup, the tools >= 11.5 apart, both arms reaching.
import sys, numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in A}
C = chm.Chains(cfg, A)
p0 = {a: C.port[a].copy() for a in A}
import os
TOP, FLOOR, X0, X1 = 82.0, 73.5, 250.0, 330.0
NEED = float(os.environ.get("NEED", "11.5"))
YS = [float(v) for v in os.environ.get("YS", "80,100,120").split(",")]
WS = [float(v) for v in os.environ.get("WS", "").split(",") if v]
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
def ball(c, R, step=10):
    return [c + rr * np.array([np.cos(np.radians(el)) * np.cos(np.radians(az)), np.cos(np.radians(el)) * np.sin(np.radians(az)), np.sin(np.radians(el))])
            for rr in (0.75 * R, R, 1.25 * R) for az in range(-180, 180, step) for el in range(30, 86, 5)]
for D in [int(v) for v in (sys.argv[1:] or (8, 10, 12))]:
    r = D / 2.0
    zc = TOP - r - 3.0; lift = max(0.0, FLOOR - zc); zc += lift; axis = TOP + lift
    for Y0 in YS:
        S = np.array([X1 - 2.0, Y0, axis + r - 1.0])
        grip = line([333.0, 125.0, 125.0], S + [0, 0, 10]) + line(S + [0, 0, 10], S) + line(S, S + [0, 0, 60])
        candL = [p0["left"]] + ball(S, float(np.linalg.norm(p0["left"] - S)))
        okL = [p for p in candL if reach("left", p, grip)]
        mid = np.array([290.0, Y0, zc])
        candR = [p0["right"]] + ball(mid, float(np.linalg.norm(p0["right"] - mid)))
        x = np.arange(X0 - 2.0, X1 + 4.01, 2.0)
        for w in (WS or np.arange(r + 4.0, r + 10.01, 2.0)):
            Ck = chm.Chains(cfg, A)
            Ck.add_block(np.array([X0 - 6, Y0 - w - 8, 41]), np.array([X1 + 8, Y0 + w + 8, TOP]),
                         (np.array([X0, Y0, axis]), np.array([X1, Y0, axis]), r), "right")
            CUT = np.vstack([np.c_[x, np.full_like(x, Y0 + s * w), np.full_like(x, zc)] for s in (-1, 1)])
            goodR = []
            for pr in candR:
                Ck.port["right"] = pr
                s_, wk = Ck.obstacle_gap("right", CUT)
                if wk.min() >= 2.5 and s_.min() >= 14.5: goodR.append((pr, float(wk.min())))
            pairs = []
            for pl in okL:
                for pr, wk in goodR:
                    C.port["left"], C.port["right"] = pl, pr
                    g = float(C.pair_gap(CUT, np.tile(S, (len(CUT), 1))).min())
                    pairs.append((g, wk, pl, pr))
            pairs.sort(key=lambda t: -t[0])
            if os.environ.get("SHOW"):
                Ck.port["right"] = p0["right"]; s0, w0 = Ck.obstacle_gap("right", CUT)
                bl = max(okL, key=lambda pl: (C.port.__setitem__("left", pl), C.port.__setitem__("right", p0["right"]), float(C.pair_gap(CUT, np.tile(S, (len(CUT), 1))).min()))[2])
                C.port["left"], C.port["right"] = bl, p0["right"]
                print("  knife port as now: shaft %.1f setup %.1f, best tools %.1f with gripper port %s" % (w0.min(), s0.min(), float(C.pair_gap(CUT, np.tile(S, (len(CUT), 1))).min()), np.round(bl).tolist()))
                for g, wk, pl, pr in pairs[:5]: print("  pair tools %.1f shaft %.1f gripper %s knife %s" % (g, wk, np.round(pl).tolist(), np.round(pr).tolist()))
            tag = "D %d Y0 %g w %g (cut %g from its side, z %.1f): gripper ports %d, knife ports clear %d" % (D, Y0, w, w - r, zc, len(okL), len(goodR))
            if not pairs or pairs[0][0] < NEED:
                print(tag, ": best tools %.1f" % (pairs[0][0] if pairs else -99), flush=True); continue
            kn = (line([250.0, 115, 115], [X0 - 2, Y0 - w, 95]) + line([X0 - 2, Y0 - w, 95], [X0 - 2, Y0 - w, zc]) + line([X0 - 2, Y0 - w, zc], [X1 + 4, Y0 - w, zc])
                  + line([X1 + 4, Y0 - w, zc], [X1 - 20, Y0 - w, zc]) + line([X1 - 20, Y0 - w, zc], [X1 - 20, Y0 - w, 100]) + line([X1 - 20, Y0 - w, 100], [X0 - 2, Y0 + w, 100])
                  + line([X0 - 2, Y0 + w, 100], [X0 - 2, Y0 + w, zc]) + line([X0 - 2, Y0 + w, zc], [X1 + 4, Y0 + w, zc]))
            hit, tried = None, set()
            for g, wk, pl, pr in pairs:
                if g < NEED: break
                k = tuple(np.round(pr, 1))
                if k in tried: continue
                tried.add(k)
                if reach("right", pr, kn): hit = (g, wk, pl, pr); break
                if len(tried) > 30: break
            if hit is None:
                print(tag, ": %d pairs >= 11.5, no knife port reachable" % sum(p[0] >= NEED for p in pairs), flush=True); continue
            g, wk, pl, pr = hit
            print(tag, ": WORKS tools %.1f knife shaft %.1f gripper port %s knife port %s (ports now: %s %s)" % (
                g, wk, np.round(pl).tolist(), np.round(pr).tolist(), np.allclose(pl, p0["left"]), np.allclose(pr, p0["right"])), flush=True)
            break

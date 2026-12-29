# Held-down tube_cut: the smallest tube diameter for which some reachable port pair keeps the tools >= 8 mm apart.
# Cuts at radius + 4 mm each side, z 76; grip on the tube's top at y 50; tube axis z 82. Geometry + IK reach.
import numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in A}
C = chm.Chains(cfg, A)
p0 = {a: C.port[a].copy() for a in A}
def line(a, b, step=4.0):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(1, int(np.linalg.norm(b - a) // step)); return [a + (b - a) * t for t in np.linspace(0, 1, n + 1)]
def reach(a, port_w, pts):
    Am = A[a]; piv = Am.pivot
    piv.port = np.asarray(p0[a], float) + off[a]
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
def work(r):
    w = r + 4.0; S = np.array([294.0, 50.0, 82.0 + r - 1.0]); sR = [250.0, 115.0, 115.0]
    grip = line([338.0, 130.0, 120.0], S + [0, 0, 10]) + line(S + [0, 0, 10], S) + line(S, S + [0, 0, 15])
    kn = (line(sR, [294 - w, 46, 95]) + line([294 - w, 46, 95], [294 - w, 46, 76]) + line([294 - w, 46, 76], [294 - w, 152, 76])
          + line([294 - w, 152, 76], [294 - w, 152, 95]) + line([294 - w, 152, 95], [294 + w, 152, 95])
          + line([294 + w, 152, 95], [294 + w, 152, 76]) + line([294 + w, 152, 76], [294 + w, 46, 76]))
    return S, w, grip, kn
S, _, _, _ = work(4.0)
mid_k = np.array([294.0, 99.0, 76.0])
candL = [p0["left"]] + [sph(S, p0["left"], np.radians(az), np.radians(el)) for az in range(-180, 180, 10) for el in range(30, 85, 5)]
candR = [p0["right"]] + [sph(mid_k, p0["right"], np.radians(az), np.radians(el)) for az in range(-180, 180, 10) for el in range(30, 85, 5)]
y = np.arange(46.0, 152.01, 1.0)
def best(r):
    S, w, grip, kn = work(r)
    okL = [p for p in candL if reach("left", p, grip)]
    okR = [p for p in candR if reach("right", p, kn)]
    X = np.vstack([np.c_[np.full_like(y, 294 + s * w), y, np.full_like(y, 76.0)] for s in (-1, 1)])
    out = (-99, None, None)
    for pl in okL:
        for pr in okR:
            C.port["left"], C.port["right"] = pl, pr
            g = float(C.pair_gap(X, np.tile(S, (len(X), 1))).min())
            if g > out[0]: out = (g, pl, pr)
    C.port["left"], C.port["right"] = p0["left"], p0["right"]
    return out, len(okL), len(okR)
for d in (12, 14, 15, 16, 17, 18, 19, 20):
    (g, pl, pr), nl, nr = best(d / 2.0)
    print("dia %2d: reachable ports %d / %d  best gap %.1f  gripper port %s  knife port %s" %
          (d, nl, nr, g, None if pl is None else np.round(pl).tolist(), None if pr is None else np.round(pr).tolist()), flush=True)

# Held-down tube_cut (no free end): ports that BOTH arms can reach (singularity-safe IK with the shaft through the
# port, all along each arm's work) and that keep the instruments apart beside the gripper's hold. Geometry + IK only
# (the housings against the camera / pole are checked later by the safety controllers).
import numpy as np, copy, sys
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in A}
C = chm.Chains(cfg, A)
port0 = {a: C.port[a].copy() for a in A}
S = np.array([294.0, 50.0, 85.0])
def line(a, b, step=4.0):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(1, int(np.linalg.norm(b - a) // step)); return [a + (b - a) * t for t in np.linspace(0, 1, n + 1)]
def knife_pts(w):
    sR = [250.0, 115.0, 115.0]
    a0, a1, b0, b1 = [294 - w, 46, 76], [294 - w, 152, 76], [294 + w, 46, 76], [294 + w, 152, 76]
    return (line(sR, [294 - w, 46, 95]) + line([294 - w, 46, 95], a0) + line(a0, a1) + line(a1, [294 - w, 152, 95])
            + line([294 - w, 152, 95], [294 + w, 152, 95]) + line([294 + w, 152, 95], b1) + line(b1, b0))
grip_pts = line([338.0, 130.0, 120.0], [294, 50, 95]) + line([294, 50, 95], S) + line(S, [294.0, 130.0, 155.0])
q0 = {a: None for a in A}
def reach(a, port_w, pts):
    Am = A[a]; piv = Am.pivot
    piv.port = np.asarray(port0[a], float) + off[a]
    q = q0[a]
    if q is None:
        q = Am.ik(pts[0] + off[a], Am.q_start)
        if q is None: return False
        q0[a] = q
    for s in np.linspace(0, 1, 25)[1:]:                       # move the port there in steps (IK continuation)
        piv.port = (1 - s) * port0[a] + s * np.asarray(port_w, float) + off[a]
        q = piv.ik(pts[0] + off[a], q)
        if q is None: return False
    for p in pts:
        q = piv.ik(p + off[a], q)
        if q is None or not Am.singularity_ok(q): return False
    return True
def sph(c, ref, az, el):
    r = np.linalg.norm(ref - c)
    return c + r * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
mid_k = np.array([294.0, 99.0, 76.0])
print("ports now reachable:", reach("left", port0["left"], grip_pts), reach("right", port0["right"], knife_pts(8.0)))
candL = [port0["left"]] + [sph(S, port0["left"], np.radians(az), np.radians(el)) for az in range(-180, 180, 20) for el in (30, 40, 50, 60, 70, 80)]
okL = [p for p in candL if reach("left", p, grip_pts)]
print("gripper ports reachable: %d of %d" % (len(okL), len(candL)))
for w in (8.0, 10.0, 12.0):
    kp = knife_pts(w)
    candR = [port0["right"]] + [sph(mid_k, port0["right"], np.radians(az), np.radians(el)) for az in range(-180, 180, 20) for el in (30, 40, 50, 60, 70, 80)]
    okR = [p for p in candR if reach("right", p, kp)]
    y = np.arange(46.0, 152.01, 2.0)
    XR = np.vstack([np.c_[np.full_like(y, x), y, np.full_like(y, 76.0)] for x in (294 - w, 294 + w)])
    best = []
    for pl in okL:
        for pr in okR:
            C.port["left"], C.port["right"] = pl, pr
            best.append((float(C.pair_gap(XR, np.tile(S, (len(XR), 1))).min()), tuple(np.round(pl)), tuple(np.round(pr))))
    best.sort(reverse=True)
    print("cuts %g mm each side of the tube: knife ports reachable %d of %d; best gaps:" % (w, len(okR), len(candR)))
    for b in best[:4]: print("   %.1f  gripper port %s  knife port %s" % b)
    C.port["left"], C.port["right"] = port0["left"], port0["right"]
    print("   (ports as now: %.1f)" % float(C.pair_gap(XR, np.tile(S, (len(XR), 1))).min()))
print("--- gap along the cuts (8 mm each side), first y with gap >= 4 / 8, per port pair")
y = np.arange(46.0, 152.01, 1.0)
pairs = [("now", port0["left"], port0["right"]), ("best", np.array([395.0, 135, 196]), np.array([261.0, 287, 186]))]
for name, pl, pr in pairs:
    C.port["left"], C.port["right"] = pl, pr
    for x in (286.0, 302.0):
        XR = np.c_[np.full_like(y, x), y, np.full_like(y, 76.0)]
        g = C.pair_gap(XR, np.tile(S, (len(XR), 1)))
        f = lambda th: y[np.argmax(g >= th)] if (g >= th).any() else None
        bad = y[g < 8]
        print(name, "cut x", x, "min %.1f at y %.0f" % (g.min(), y[g.argmin()]), "< 8 mm for y", (bad.min(), bad.max()) if len(bad) else None)
print("--- beside the grip (y 46 - 62): how far out must each cut run for 8 mm / 4 mm (ports as now / best)?")
yy = np.arange(46.0, 62.01, 1.0)
for name, pl, pr in pairs:
    C.port["left"], C.port["right"] = pl, pr
    for sgn, nm in ((-1, "A (-x)"), (1, "B (+x)")):
        out = []
        for th in (8.0, 4.0):
            w_ok = next((w for w in np.arange(8.0, 30.1, 0.5) if C.pair_gap(np.c_[np.full_like(yy, 294 + sgn * w), yy, np.full_like(yy, 76.0)], np.tile(S, (len(yy), 1))).min() >= th), None)
            out.append(w_ok)
        print(name, "cut", nm, "offset for 8 mm:", out[0], "for 4 mm:", out[1])

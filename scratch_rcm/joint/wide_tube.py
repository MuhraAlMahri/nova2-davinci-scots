# Held-down tube_cut: how wide must the tube be so the knife (cuts at radius+4 mm each side) stays >= 8 mm from the
# gripper (holding the tube's top beside the cut start)? Tube centre z 82 kept; geometry only (pair_gap).
import numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
C = chm.Chains(cfg, A)
p0 = {a: C.port[a].copy() for a in A}
pairs = [("ports now", p0["left"], p0["right"]), ("best reachable", np.array([395.0, 135, 196]), np.array([261.0, 287, 186]))]
y = np.arange(46.0, 152.01, 1.0)
for name, pl, pr in pairs:
    C.port["left"], C.port["right"] = pl, pr
    print("==", name)
    for r in (4, 6, 8, 10, 12, 14, 16, 18, 20):
        S = np.array([294.0, 50.0, 82.0 + r - 1.0]); w = r + 4.0
        g = {}
        for sg, nm in ((-1, "A"), (1, "B")):
            X = np.c_[np.full_like(y, 294 + sg * w), y, np.full_like(y, 76.0)]
            g[nm] = float(C.pair_gap(X, np.tile(S, (len(X), 1))).min())
        print("  tube dia %2d mm: cut A min gap %5.1f  cut B min gap %5.1f" % (2 * r, g["A"], g["B"]))
# Can both arms reach their work with the best ports for a 20 mm tube (cuts 14 mm out, grip at z 91)?
from nova2scots.geometry import arm_offset
off = {a: arm_offset(cfg, a) for a in A}
def line(a, b, step=4.0):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(1, int(np.linalg.norm(b - a) // step)); return [a + (b - a) * t for t in np.linspace(0, 1, n + 1)]
def reach(a, port_w, pts):
    Am = A[a]; piv = Am.pivot
    piv.port = np.asarray(p0[a], float) + off[a]
    q = Am.ik(pts[0] + off[a], Am.q_start)
    if q is None: return "no start"
    for s in np.linspace(0, 1, 25)[1:]:
        piv.port = (1 - s) * p0[a] + s * np.asarray(port_w, float) + off[a]
        q = piv.ik(pts[0] + off[a], q)
        if q is None: return "port move"
    for p in pts:
        q = piv.ik(p + off[a], q)
        if q is None: return "ik at %s" % np.round(p)
        if not Am.singularity_ok(q): return "singular at %s" % np.round(p)
    return "ok"
r = 10.0; w = r + 4; S = np.array([294.0, 50.0, 91.0])
grip = line([338.0, 130.0, 120.0], [294, 50, 101]) + line([294, 50, 101], S) + line(S, S + [0, 0, 15])
sR = [250.0, 115.0, 115.0]
kn = (line(sR, [294 - w, 46, 95]) + line([294 - w, 46, 95], [294 - w, 46, 76]) + line([294 - w, 46, 76], [294 - w, 152, 76])
      + line([294 - w, 152, 76], [294 - w, 152, 95]) + line([294 - w, 152, 95], [294 + w, 152, 95])
      + line([294 + w, 152, 95], [294 + w, 152, 76]) + line([294 + w, 152, 76], [294 + w, 46, 76]))
for name, pl, pr in pairs:
    print(name, "gripper:", reach("left", pl, grip), " knife:", reach("right", pr, kn))

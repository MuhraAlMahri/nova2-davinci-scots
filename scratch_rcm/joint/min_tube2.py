# Held-down tube, half sunk (axis z 82): the cuts go 2 mm under its bottom (z 82 - r - 2), radius + 4 mm each side.
# Gap along the knife's whole way (down into each cut start beside the grip, the cuts) with the ports from min_tube.py.
import numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
C = chm.Chains(cfg, A)
C.port["left"], C.port["right"] = np.array([387.0, 128, 207]), np.array([261.0, 287, 186])
def line(a, b, step=1.0):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(1, int(np.linalg.norm(b - a) // step)); return [a + (b - a) * t for t in np.linspace(0, 1, n + 1)]
for d in (17, 18, 19, 20, 21, 22):
    r = d / 2; w = r + 4; z = 82 - r - 2; S = np.array([294.0, 50.0, 82 + r - 1])
    out = []
    for s in (-1, 1):
        x = 294 + s * w
        X = np.array(line([x, 46, 100], [x, 46, z]) + line([x, 46, z], [x, 152, z]))
        out.append(float(C.pair_gap(X, np.tile(S, (len(X), 1))).min()))
    print("dia %d: cut z %.1f  min gap cut A %.1f  cut B %.1f" % (d, z, *out))
print("--- where (dia 19), cut B side")
r = 9.5; w = r + 4; S = np.array([294.0, 50.0, 82 + r - 1]); x = 294 + w
for z in (100, 95, 90, 85, 80, 76, 70.5):
    g = [float(C.pair_gap(np.array([[x, yy, z]]), S[None])[0]) for yy in (46, 50, 55, 60, 70, 90, 120)]
    print("z %5.1f  y 46/50/55/60/70/90/120:" % z, " ".join("%5.1f" % v for v in g))
print("--- dia 19, cut A side")
x = 294 - w
for z in (100, 90, 80, 76, 70.5):
    g = [float(C.pair_gap(np.array([[x, yy, z]]), S[None])[0]) for yy in (46, 50, 55, 60, 70, 90, 120)]
    print("z %5.1f  y 46/50/55/60/70/90/120:" % z, " ".join("%5.1f" % v for v in g))
for d in (16, 17, 18, 19):
    r = d / 2; w2 = r + 4; z = 82 - r - 2; S2 = np.array([294.0, 50.0, 82 + r - 1])
    m = min(float(C.pair_gap(np.array([[294 + s * w2, yy, z] for yy in np.arange(46, 153.0)]), np.tile(S2, (107, 1))).min()) for s in (-1, 1))
    print("dia %d: cuts only (at depth z %.1f) min gap %.1f" % (d, z, m))
print("--- smaller tubes, cuts only (knife enters and leaves at the far end)")
for pn, PL, PR in (("now", None, None), ("moved", np.array([387.0, 128, 207]), np.array([261.0, 287, 186]))):
    if PL is None:
        C2 = chm.Chains(cfg, A); PL, PR = C2.port["left"], C2.port["right"]
    C.port["left"], C.port["right"] = PL, PR
    for d in (8, 10, 12, 14, 15, 16):
        r = d / 2; w2 = r + 4; z = 82 - r - 2; S2 = np.array([294.0, 50.0, 82 + r - 1])
        m = [float(C.pair_gap(np.array([[294 + s * w2, yy, z] for yy in np.arange(46, 153.0)]), np.tile(S2, (107, 1))).min()) for s in (-1, 1)]
        print("ports %s dia %d: depth z %.1f  cut A %.1f  cut B %.1f" % (pn, d, z, *m))

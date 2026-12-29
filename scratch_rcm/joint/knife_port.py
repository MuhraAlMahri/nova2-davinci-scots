# 18 mm held-down tube, tools 4 mm apart: a knife port (reachable, singularity-safe) whose wrist + shaft stays out of
# the silicone block and the tube along both cuts (z 73.5) - the moved port (261, 287, 186) lays the shaft so flat it
# runs ~17 mm through the block behind the blade (stuck at 39.9 s, the chain mask) - and keeps the tools apart beside
# the grip. The gripper's port stays (387, 128, 207).
import numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_wide.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in A}
C = chm.Chains(cfg, A)
C.add_block(np.array([271.5, 40, 41]), np.array([316.5, 158, 82]), (np.array([294.0, 48, 85.5]), np.array([294.0, 150, 85.5]), 9.0), "right")
p0 = {a: C.port[a].copy() for a in A}
S = np.array([294.0, 50.0, 93.5]); zc = 73.5
y = np.arange(46.0, 152.01, 2.0)
CUT = np.vstack([np.c_[np.full_like(y, x), y, np.full_like(y, zc)] for x in (281.0, 307.0)])
def line(a, b, step=4.0):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(1, int(np.linalg.norm(b - a) // step)); return [a + (b - a) * t for t in np.linspace(0, 1, n + 1)]
sR = [250.0, 115.0, 115.0]
kn = line(sR, [281, 152, 95]) + line([281, 152, 95], [281, 152, zc]) + list(CUT[:len(y)][::-1]) + line([281, 46, zc], [281, 70, zc]) \
    + line([281, 70, zc], [281, 70, 100]) + line([281, 70, 100], [307, 152, 100]) + line([307, 152, 100], [307, 152, zc]) + list(CUT[len(y):][::-1])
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
def score(pr):
    C.port["right"] = pr
    s, w = C.obstacle_gap("right", CUT)
    g = C.pair_gap(CUT, np.tile(S, (len(CUT), 1)))
    return float(w.min()), float(s.min()), float(g.min())
for nm, pr in (("now (moved)", p0["right"]), ("old", np.array([227.5, 224.6, 243.8]))):
    print(nm, np.round(pr).tolist(), "shaft-block %.1f setup %.1f tools %.1f" % score(pr))
mid = np.array([294.0, 99.0, zc])
cand = [sph(mid, p0["right"], np.radians(az), np.radians(el)) for az in range(-180, 180, 10) for el in range(35, 86, 5)]
res = []
for pr in cand:
    w, s, g = score(pr)
    if w >= 2.5 and s >= 14.5 and g >= 8.0:
        res.append((g, w, s, pr))
res.sort(key=lambda x: -x[0])
print("candidates passing geometry:", len(res))
n = 0
for g, w, s, pr in res:
    if reach("right", pr, kn):
        print("REACHABLE knife port", np.round(pr).tolist(), "tools %.1f shaft-block %.1f setup %.1f" % (g, w, s), flush=True)
        n += 1
        if n >= 5: break
print("--- frontier (geometry only): best shaft clearance to the block / tube per tools' gap at the grip")
best = {}
for pr in cand:
    w, s, g = score(pr)
    if s < 14.5: continue
    k = int(min(g, 14) // 2) * 2
    if k not in best or w > best[k][0]: best[k] = (w, g, pr)
for k in sorted(best): print("tools >= %d: shaft clearance %.1f (tools %.1f) port %s" % (k, best[k][0], best[k][1], np.round(best[k][2]).tolist()))

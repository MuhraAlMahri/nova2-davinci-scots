# Held-down tube_cut (the tube on the block all along, the gripper holding its start down at (294, 50, 85), both cuts
# y 46 -> 152 at x 286 / 302, z 76): which port positions keep the two instruments apart (real chains, chains.py)?
# Each port is moved over a sphere around its tip's work point at the same distance (the instrument's reach).
import numpy as np, copy, itertools
from nova2scots import config, synthesis, coop
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks["tube_cut"]); routes, _ = build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, routes, lambda *x: None)
C = P.chains
S = np.array([294.0, 50.0, 85.0])
y = np.arange(46.0, 152.01, 2.0)
XR = np.vstack([np.c_[np.full_like(y, x), y, np.full_like(y, 76.0)] for x in (286.0, 302.0)])
port0 = {a: C.port[a].copy() for a in ("right", "left")}
mid_k = np.array([294.0, 99.0, 76.0])
def gap(pl, pr):
    C.port["left"], C.port["right"] = pl, pr
    return float(C.pair_gap(XR, np.tile(S, (len(XR), 1))).min())
print("now: gripper port", port0["left"], "knife port", port0["right"], "min gap %.1f" % gap(port0["left"], port0["right"]))
def sph(center, ref, az, el):
    r = np.linalg.norm(ref - center)
    return center + r * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
def angles(center, p):
    v = p - center; return np.degrees(np.arctan2(v[1], v[0])), np.degrees(np.arcsin(v[2] / np.linalg.norm(v)))
print("gripper port angles now (az, el) %.0f %.0f; knife %.0f %.0f" % (*angles(S, port0["left"]), *angles(mid_k, port0["right"])))
res = []
for az in range(-180, 180, 15):
    for el in range(30, 86, 10):
        pl = sph(S, port0["left"], np.radians(az), np.radians(el))
        res.append((gap(pl, port0["right"]), az, el, np.round(pl, 1).tolist()))
res.sort(reverse=True)
print("gripper port moved (knife's as now): best")
for r in res[:10]: print("  gap %.1f az %d el %d port %s" % r)
res = []
for az in range(-180, 180, 15):
    for el in range(30, 86, 10):
        pr = sph(mid_k, port0["right"], np.radians(az), np.radians(el))
        res.append((gap(port0["left"], pr), az, el, np.round(pr, 1).tolist()))
res.sort(reverse=True)
print("knife port moved (gripper's as now): best")
for r in res[:10]: print("  gap %.1f az %d el %d port %s" % r)
print("--- both ports moved together (coarse), and the cuts starting at y 46 / 56 / 62")
L_c = [sph(S, port0["left"], np.radians(az), np.radians(el)) for az in range(-180, 180, 30) for el in (30, 45, 60, 75)]
R_c = [sph(mid_k, port0["right"], np.radians(az), np.radians(el)) for az in range(-180, 180, 30) for el in (30, 45, 60, 75)]
for y0 in (46.0, 56.0, 62.0):
    yy = np.arange(y0, 152.01, 2.0)
    XR = np.vstack([np.c_[np.full_like(yy, x), yy, np.full_like(yy, 76.0)] for x in (286.0, 302.0)])
    best = max((gap(pl, pr), tuple(np.round(pl)), tuple(np.round(pr))) for pl in L_c for pr in R_c)
    print("cuts from y", y0, "best gap %.1f gripper port %s knife port %s" % best, "| ports as now %.1f" % gap(port0["left"], port0["right"]))
# the tips alone: knife tip at cut B beside the grip, both 4 mm radius
print("tip centres at y 50: %.1f mm apart -> surfaces <= %.1f" % (np.linalg.norm(np.array([302, 50, 76.0]) - S), np.linalg.norm(np.array([302, 50, 76.0]) - S) - 2 * C.r))

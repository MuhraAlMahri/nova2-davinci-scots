"""Wide wax, draw cut: the knife's blade flat along +x (tip at +x), edge +y, pulled toward +y across the wax; the
nozzle trails in front (-y) of it. Scan ports per arm: an IK chain along the needed paths (singularity limits,
wrist limits, joint continuity). Usage: PYTHONPATH=. python scratch_rcm/wide_port_scan.py knife|nozzle cx cy R"""
import itertools, sys
import numpy as np
from nova2scots import config, geometry
from nova2scots.arm import Arm

which = sys.argv[1]
cx, cy, R = (float(v) for v in sys.argv[2:5])
NS = 4                                                       # strips (passes) per layer
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
cfg.rcm.arms.right.blade.x4 = [0.0, 0.0, 1.0]
cfg.rcm.arms.right.blade.z4 = [1.0, 0.0, 0.0]
arm = "right" if which == "knife" else "left"
A = Arm(cfg, arm); P = A.pivot; off = geometry.arm_offset(cfg, arm)
e = 26.6
w = 2 * R / NS
mids = [cx - R + (k + 0.5) * w for k in range(NS)]


def paths():
    out = []
    if which == "knife":
        for k, m in enumerate(mids):
            xt = m + e / 2                                       # blade centred on the strip, tip at +x
            ys = np.arange(cy - R - 6, cy + R + 6.1, 4.0)
            for z in (100.0, 104.0):
                out.append([np.array([xt, y, z]) for y in ys])  # the draw cut
            out.append([np.array([xt, cy + R + 6, z]) for z in np.arange(100, 112.1, 4)])     # up at the back
            out.append([np.array([xt, y, 112.0]) for y in ys[::-1]])                         # back over the wax
    else:
        for m in mids:
            ys = np.arange(cy - R + 2, cy + R - 1, 4.0)
            for dx in (-6.0, 6.0):
                for z in (104.0, 110.0):
                    out.append([np.array([m + dx, y, z]) for y in ys])
    return out


PATHS = paths()


def walk(path, q):
    worst = 0.0
    prev = path[0]
    for p in path[1:]:
        for f in np.linspace(0.25, 1.0, 4):
            qq = P.ik(prev + f * (p - prev) + off, q)
            if qq is None or np.abs(qq - q).max() > 12.0 or not A.singularity_ok(qq):
                return None, prev + f * (p - prev)
            q = qq
        prev = p
    return q, None


def start(p):
    for d in (60, 100, 140, 180):
        q0 = P.ik(P.port + d * P.d0, A.q_start)
        if q0 is None:
            continue
        # walk from the axis point to p
        a, b = P.port + d * P.d0 - off, np.asarray(p, float)
        q = q0
        ok = True
        for f in np.linspace(0.05, 1.0, 40):
            qq = P.ik(a + f * (b - a) + off, q)
            if qq is None or np.abs(qq - q).max() > 12.0:
                ok = False
                break
            q = qq
        if ok and A.singularity_ok(q):
            return q
    return None


def evaluate(port):
    P.port = np.asarray(port, float) + off
    bad = 0
    first = None
    for path in PATHS:
        q = start(path[0])
        if q is None:
            bad += len(path)
            first = first or ("start", tuple(np.round(path[0], 0)))
            continue
        q, fail = walk(path, q)
        if fail is not None:
            bad += 1
            first = first or ("break", tuple(np.round(fail, 0)))
    return bad, first


if which == "knife":
    grid = itertools.product(range(220, 341, 20), range(140, 281, 20), range(160, 261, 20))
else:
    grid = itertools.product(range(360, 481, 20), range(80, 241, 20), range(160, 301, 20))
cur = list(cfg.rcm.arms[arm].port)
print("current", cur, evaluate(cur), flush=True)
for port in grid:
    bad, first = evaluate(port)
    if bad == 0:
        print("OK", port, flush=True)

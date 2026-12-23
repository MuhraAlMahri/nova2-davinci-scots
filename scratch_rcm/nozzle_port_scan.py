"""Scan nozzle (left) ports for 'dentist' suction: the nozzle trails D mm behind the knife's blade (-x of it) over the
strip being cut, while the knife slices +x. Per port: left-arm IK along the trailing path (straight wrist, through the
port), and the min body gap (tools.gap_pairs) to the knife over the slice, both strips. Usage:
PYTHONPATH=. python scratch_rcm/nozzle_port_scan.py"""
import itertools, sys
import numpy as np
from nova2scots import config, geometry, tools
from nova2scots.arm import Arm
from nova2scots.vendor import kinematics as kin

cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
off = geometry.arm_offset(cfg, "left")
N = Arm(cfg, "left"); P = N.pivot
cx, cy, R = 317.3, 121.6, 22.0
strips = [(119.3, 132.6), (97.3, 110.6)]          # (knife ty, nozzle y): rim strip first, then centre
Ds = [float(v) for v in (sys.argv[1:] or [32, 36, 40])]
XK = np.arange(cx - R - 6, cx + R + 6.1, 4.0)


def reach(port):
    P.port = np.asarray(port, float) + off
    pts = [np.array([x, y, z]) for (_, y) in strips for z in (102.0, 108.0)
           for x in np.arange(cx - R - 6 - max(Ds), cx + R - 4, 6.0)]
    q = None
    for d in (60, 100, 140):
        q0 = P.ik(P.port + d * P.d0, N.q_start)
        if q0 is not None:
            q = P.ik(pts[0] + off, q0)
            if q is not None:
                break
    if q is None:
        return None
    worst = 0.0
    for p in pts:
        qq = P.ik(p + off, q)
        if qq is None or np.abs(qq - q).max() > 25:
            return None
        q = qq
        worst = max(worst, kin.conditioning(q))
    return worst


def gaps(port):
    cfg.rcm.arms.left.port = list(map(float, port))
    out = {}
    for D in Ds:
        g = 1e9
        for ty, yn in strips:
            for z0 in (100.0, 104.0):
                PR = np.array([[x, ty, z0] for x in XK])
                PL = np.array([[x - D, yn, z0 + 4.0] for x in XK])
                g = min(g, float(tools.gap_pairs(cfg, PR, PL).min()))
        out[D] = round(g, 1)
    return out


print("current port", cfg.rcm.arms.left.port, gaps(list(cfg.rcm.arms.left.port)), "cond", reach(list(cfg.rcm.arms.left.port)))
rows = []
for x, y, z in itertools.product(range(300, 431, 20), range(80, 241, 20), range(160, 261, 20)):
    g = gaps((x, y, z))
    if max(g.values()) < 20:
        continue
    c = reach((x, y, z))
    if c is None:
        continue
    rows.append(((x, y, z), g, round(c, 1)))
    print((x, y, z), g, "cond", round(c, 1), flush=True)

"""Prototype: knife pivoting about its port, wrist holding a fixed world blade frame. Wrist angles along the slices."""
import numpy as np
from nova2scots import config, instrument as ins
from nova2scots.arm import Arm
from nova2scots.rcm import _rot_between
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
A = Arm(cfg, "right"); P = A.pivot; g = A.geo; off = arm_offset(cfg, "right")
def R4_of(x4, z4):
    x4, z4 = np.asarray(x4, float), np.asarray(z4, float); return np.column_stack([x4, np.cross(z4, x4), z4])
def decompose(M):
    b = np.arcsin(np.clip(M[2, 1], -1, 1)); c = np.arctan2(-M[2, 0], M[2, 2]); a = np.arctan2(-M[0, 1], M[1, 1])
    return np.array([a, b, c])
def solve(p, R4, port):
    z4 = R4[:, 2]; z3 = None; w = p - (g.d + g.e) * z4
    for _ in range(30):
        s = (w - port) / np.linalg.norm(w - port)
        Rf = A.R_yaw.T @ _rot_between(P.d0, s) @ A.R_yaw @ A.R_flange          # flange (base frame)
        R1 = A.R_yaw @ Rf @ ins.T01("right", g)[:3, :3]                        # frame 1 (planning)
        th = decompose(R1.T @ R4)
        R3 = R1 @ ins.T12(th[0], g)[:3, :3] @ ins.T23(th[1], g)[:3, :3]
        w_new = p - g.e * z4 - g.d * R3[:, 2]
        if np.linalg.norm(w_new - w) < 1e-6: break
        w = w_new
    return th, w, s
lim = np.radians([150, 65, 87.5])
port0 = P.port
for name, R4 in (("x4 up", R4_of([0, 0, 1], [0, -1, 0])), ("x4 down", R4_of([0, 0, -1], [0, -1, 0]))):
    for dz in (0, 8):
        worst = 0; bad = []
        for z in (92, 96, 100):
            for x in np.arange(310, 356, 5.0):
                p = np.array([x, 108.0, z + dz]) + off
                th, w, s = solve(p, R4, port0 + [0, 0, 0])
                r = np.abs(th) / lim
                worst = max(worst, r.max())
                if r.max() > 1: bad.append((x, z))
        print(name, dz, "worst fraction of limits", round(worst, 2), "bad", bad[:4], "eg deg", np.degrees(th).round(1))

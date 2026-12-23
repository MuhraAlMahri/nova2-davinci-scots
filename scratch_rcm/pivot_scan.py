"""Shafts-monitor value along the wax slices for trial knife pivots (shaft = tip -> through pivot, its length)."""
import numpy as np, sys
from nova2scots import config, monitors as mon
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
L = float(cfg.instrument.get("shaft_length", 400.0))
PN = np.array(cfg.rcm.arms.left.port, float)
def shaft(t, P):
    t = np.asarray(t, float); d = (P - t) / np.linalg.norm(P - t); return (t, t + L * d)
nozzle = shaft([350, 80, 125], PN)
def scan(PK, zs=(82, 86, 90), out=4.0):
    cx, cy, R = 332.3, 121.6, 15.0
    worst = (1e9, None)
    for z in zs:
        for x in np.arange(cx - R - out, cx + R + out + 0.1, 2.0):
            r = mon.shafts(shaft([x, cy, z], PK), nozzle, cfg)
            m = r.value - r.threshold
            if m < worst[0]: worst = (m, (round(x, 1), z), r.note)
    return worst
PK0 = np.array(cfg.rcm.arms.right.port, float)
print("L", L, "current", scan(PK0))
for dx in (-10, -5, 0, 5):
    for dy in (-10, -5, 0, 5):
        for dz in (0, 10, 20):
            print(dx, dy, dz, scan(PK0 + [dx, dy, dz]))

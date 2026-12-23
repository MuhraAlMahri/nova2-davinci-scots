"""Wide wax (R 22, two knife passes per layer): IK, wrist limits, singularity along the knife's two pass lines and the
nozzle's sweep area."""
import sys; from pathlib import Path; sys.path.insert(0, str(Path.cwd()))
import numpy as np
from nova2scots import config
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup(sys.argv[1]), "wax_layers")
cx, cy, R = 332.3, 121.6, 22.0
def line(arm, pts, label):
    A = Arm(cfg, arm); off = arm_offset(cfg, arm); q = None; bad = []
    for p in pts:
        qq = A.ik(np.asarray(p) + off, A.q_start if q is None else q)
        if qq is None or not A.singularity_ok(qq):
            bad.append(tuple(np.round(p, 1))); continue
        q = qq
    print(f"{label}: {len(pts) - len(bad)}/{len(pts)} ok", ("bad e.g. " + str(bad[:4])) if bad else "")
xs = np.arange(cx - R - 6, cx + R + 6.1, 2.0)
for ty in (cy - R - 2.5, cy + R + 2.5 - 26.6):
    for z in (100.0, 104.0, 114.0):
        line("right", [(x, ty, z) for x in xs], f"knife pass tip y {ty:.1f} z {z}")
for y in np.arange(cy - R + 3, cy + R - 2, 5.0):
    line("left", [(x, y, 108.0) for x in np.arange(cx - R + 3, cx + R - 2, 2.0)], f"nozzle row y {y:.1f} z 108")

# Held-down tube, its bottom at z 76.5 (cuts z 73.5, the knife's certified floor), moved ports: exact tool gap at the
# cuts' ends beside the grip (y 46) per diameter; the relative controller (2.5 mm cells) certified the 16 mm one only
# from the gripper's y + 6 (cut A) / + 8 (cut B) on
import numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_wide.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
C = chm.Chains(cfg, A)
for d in (16, 18, 20, 22, 24):
    r = d / 2; S = np.array([294.0, 50.0, 76.5 + 2 * r - 1]); w = r + 4
    row = []
    for yy in (46.0, 50.0, 56.0, 58.0):
        row.append("y%g A %.1f B %.1f" % (yy, *[float(C.pair_gap(np.array([[294 + s * w, yy, 73.5]]), S[None])[0]) for s in (-1, 1)]))
    print("dia %d: " % d + " | ".join(row))

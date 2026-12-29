# 16 mm held-down tube, moved knife port: the knife's wrist + shaft to the block / tube (chains.obstacle_gap) at its
# cut points and depths; the own table's chain mask wants >= work_min + half a cell diagonal
import numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_wide.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
C = chm.Chains(cfg, A)
print("work_min", C.work_min, "setup_min", C.setup_min, "knife port", C.port["right"])
for x in (282.0, 306.0):
    for y in (46, 100, 140, 152):
        row = []
        for z in (76.0, 73.5, 71.0):
            s, w = C.obstacle_gap("right", np.array([[x, y, z]]))
            row.append("z %.1f: setup %.1f shaft %.1f" % (z, s[0], w[0]))
        print("x %g y %g  " % (x, y) + " | ".join(row))

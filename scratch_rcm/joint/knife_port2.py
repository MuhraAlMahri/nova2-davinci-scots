# where along the cuts the knife's shaft is in the block / tube (18 mm held-down tube, block x 271.5 - 316.5, y 40 - 158)
import numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_wide.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
C = chm.Chains(cfg, A)
C.add_block(np.array([271.5, 40, 41]), np.array([316.5, 158, 82]), None)
Ct = chm.Chains(cfg, A)
Ct.work_caps.append(("tube", np.array([294.0, 48, 85.5]), np.array([294.0, 150, 85.5]), 9.0, "right"))
for nm, pr in (("moved", np.array([261.0, 287, 186])), ("old", np.array([227.5, 224.6, 243.8]))):
    C.port["right"] = Ct.port["right"] = pr
    for x in (281.0, 307.0):
        for z in (73.5, 76.0):
            X = np.array([[x, yy, z] for yy in (46, 60, 100, 140, 152)])
            print(nm, "x", x, "z", z, "block", np.round(C.obstacle_gap("right", X)[1], 1).tolist(), "tube", np.round(Ct.obstacle_gap("right", X)[1], 1).tolist())

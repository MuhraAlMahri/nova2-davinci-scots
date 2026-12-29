# 16 mm tube raised 2.5 mm (axis z 84.5: the knife is certified only down to z ~71, 10 mm over the setup's floor):
# cuts at z 73.5 (3 mm under its bottom), grip z 91.5; tools along the cuts, moved ports
import numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_wide.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
C = chm.Chains(cfg, A)
for zc, zg in ((71.0, 89.0), (73.5, 91.5)):
    S = np.array([294.0, 50.0, zg])
    m = [float(C.pair_gap(np.array([[294 + s * 12.0, yy, zc] for yy in np.arange(46, 153.0)]), np.tile(S, (107, 1))).min()) for s in (-1, 1)]
    print("cuts z %.1f grip z %.1f: cut A %.1f cut B %.1f" % (zc, zg, *m))

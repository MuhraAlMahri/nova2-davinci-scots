import copy, numpy as np
from nova2scots import config
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"), "tube_cut_free_end")
c2 = copy.deepcopy(cfg)
c2.rcm.arms.right.blade = {"x4": [0.0, 0.0, 1.0], "z4": [1.0, 0.0, 0.0]}
c2 = config._wrap(c2) if not hasattr(c2.rcm.arms.right.blade, "x4") else c2
A = Arm(c2, "right"); off = arm_offset(c2, "right")
for x in (300.0, 303.0, 306.0):
  for z in (76.0, 90.0):
    row = []
    for y in (60, 70, 80, 100, 120, 140, 155, 165):
        p = np.array([x, y, z]); st = A.pivot.straight_tip(p + off)
        row.append("--" if st is None else f"{np.degrees(st[1]).round(0).astype(int).tolist()}")
    print(x, z, row)

import copy, time, numpy as np
from nova2scots import config, synthesis
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"), "tube_cut_free_end")
c2 = copy.deepcopy(cfg)
c2.rcm.arms.right.blade = {"x4": [0.0, 0.0, 1.0], "z4": [1.0, 0.0, 0.0], "nominal": [303.0, 115.0, 76.0]}
t = time.time()
c, info = synthesis.load_or_synthesize(c2, "right", "numpy")
print(info, round(time.time() - t, 1))
off = arm_offset(c2, "right")
for z in (76.0, 80.0, 90.0, 100.0):
    print(z, [int(c.in_domain(np.array([303.0, y, z]) + off)) for y in range(55, 171, 5)])
for x in (296.0, 300.0, 306.0):
    print("x", x, [int(c.in_domain(np.array([x, y, 76.0]) + off)) for y in range(55, 171, 5)])

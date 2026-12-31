import numpy as np
from nova2scots import config, synthesis, turn
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"), "tube_cut_free_end")
arm, c1, c2 = turn.phase_configs(cfg, "tube_cut_free_end")
k2, _ = synthesis.load_or_synthesize(c2, "right", "numpy")
off = arm_offset(cfg, "right")
for z in (100, 110, 115, 120):
    for x in (250, 260, 270, 280, 290):
        print(z, x, "".join("#" if k2.in_domain(np.array([x, y, z], float) + off) and len(k2.safe_inputs(np.array([x, y, z], float) + off)) == 729 else "." for y in range(60, 181, 5)))

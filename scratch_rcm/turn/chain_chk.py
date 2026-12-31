import numpy as np
from nova2scots import config, turn
from nova2scots.arm import Arm
from nova2scots.chains import Chains
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"), "tube_cut_free_end")
arm, c1, c2 = turn.phase_configs(cfg, "tube_cut_free_end")
ch = Chains(c2, {a: Arm(c2, a) for a in ("right", "left")})
rb = c2.task.rope_box; c, h = np.asarray(rb.center_xy, float), np.asarray(rb.size_xy, float) / 2
tb = c2.task.tube
e0, e1 = (np.array([*map(float, xy), float(tb.z)]) for xy in tb.ends)
ch.add_block(np.array([c[0]-h[0], c[1]-h[1], rb.z[0]]), np.array([c[0]+h[0], c[1]+h[1], rb.z[1]]), (e0, e1, float(tb.radius)), "right")
ch.work_min = 2.0
print("bodies right", np.round(ch.offs["right"], 1).tolist())
for p in ([302, 78, 76], [302, 120, 76], [300, 120, 76], [302, 70, 76], [286, 70, 76], [282, 70, 104]):
    s, w = ch.obstacle_gap("right", np.array([p], float))
    print(p, "setup", round(float(s[0]), 1), "work", round(float(w[0]), 1), "blade-tube", round(float(ch.blade_tube_gap("right", np.array([p], float))[0]), 2))

import copy, numpy as np
from nova2scots import config, synthesis, turn
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"), "tube_cut_free_end")
arm, c1, c2 = turn.phase_configs(cfg, "tube_cut_free_end")
T = turn.Turn(c1, c2, "tube_cut_free_end", arm)
off = arm_offset(cfg, "right")
k1, _ = synthesis.load_or_synthesize(c1, "right", "numpy")
k2, _ = synthesis.load_or_synthesize(c2, "right", "numpy")
kl, _ = synthesis.load_or_synthesize(c1, "left", "numpy")
t = cfg.tasks.tube_cut_free_end
for name, ctrl, pts in (("straight", k1, list(t.cut.targets) + [t.turn.at, t.start_right, [286,152,86], [302,77,86]]),
                        ("flat", k2, list(t.cut.under) + [t.turn.at, [302,162,100], t.goal_right])):
    for p in pts:
        x = np.asarray(p, float) + off
        print(name, p, ctrl.in_domain(x), len(ctrl.safe_inputs(x)) if ctrl.in_domain(x) else 0)
offl = arm_offset(cfg, "left")
for p in (t.grasp.point, t.grasp.lift_to, t.start_left):
    x = np.asarray(p, float) + offl; print("grip", p, kl.in_domain(x), len(kl.safe_inputs(x)) if kl.in_domain(x) else 0)

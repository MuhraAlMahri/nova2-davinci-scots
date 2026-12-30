# tube_cut: the move to the start over a via point (the knife's start raised / moved), raised home -> via -> start
import numpy as np
from nova2scots import config, hardware
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
t = cfg.tasks.tube_cut
ik = lambda a, p, seed=None: A[a].ik(np.asarray(p, float) + arm_offset(cfg, a), A[a].q_start if seed is None else seed)
q0 = {a: ik(a, t[f"start_{a}"]) for a in A}
home = hardware.home_joints(cfg)
for d in ([0, 0, 30], [0, 0, 60], [-20, 0, 40], [0, 40, 40], [0, -40, 40], [20, 40, 60], [-20, 60, 60]):
    v = np.asarray(t.start_right, float) + d
    qv = {"right": ik("right", v, q0["right"]), "left": q0["left"]}
    if qv["right"] is None: print(d, "no IK"); continue
    s1, i1 = hardware.plan_goto(cfg, home, qv)
    s2, i2 = hardware.plan_goto(cfg, qv, q0) if s1 is not None else (None, ["-"])
    print(d, "home->via:", i1 if s1 is not None else i1[-2], "| via->start:", i2 if s2 is not None else i2[-2], flush=True)

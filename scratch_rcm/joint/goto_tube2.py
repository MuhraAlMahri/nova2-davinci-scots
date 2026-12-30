# as goto_tube.py, the full reasons and the fallback over the raised home (hardware.goto_start), rope_cut for reference
import sys, numpy as np
from nova2scots import config, hardware
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
for setup, task in (("scratch_rcm/joint/params_rope_cut_joint.yaml", "rope_cut"), ("scratch_rcm/joint/params_tube_cut_joint.yaml", "tube_cut")):
    cfg = config.for_task(config.load_setup(setup), task)
    A = {a: Arm(cfg, a) for a in ("right", "left")}
    t = cfg.tasks[task]
    q0 = {a: A[a].ik(np.asarray(t[f"start_{a}"], float) + arm_offset(cfg, a), A[a].q_start) for a in A}
    q_home = {a: np.asarray(cfg.arms[a].start_joints_deg, float) for a in A}
    home = hardware.home_joints(cfg)
    print("==", task, "port right", cfg.rcm.arms.right.port)
    s, i = hardware.plan_goto(cfg, q_home, q0); print(" direct:", i if s is not None else "\n   ".join(i))
    s1, i1 = hardware.plan_goto(cfg, q_home, home); print(" teleop -> raised home:", i1 if s1 is not None else "\n   ".join(i1))
    s2, i2 = hardware.plan_goto(cfg, home, q0); print(" raised home -> start:", i2 if s2 is not None else "\n   ".join(i2))

# tube_cut on the real-arm path: the slow model-checked move (hardware.plan_goto) from nova2's teleop start to the
# plan start refused ("no path is clear", knife port moved). Which knife start points does it reach?
import itertools, numpy as np
from nova2scots import config, hardware
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
q_home = {a: np.asarray(cfg.arms[a].start_joints_deg, float) for a in A}
t = cfg.tasks.tube_cut
qL = A["left"].ik(np.asarray(t.start_left, float) + arm_offset(cfg, "left"), A["left"].q_start)
for dx, dy, dz in itertools.product((0, -10, 10), (0, 15, -15), (0, 15, 30)):
    sr = np.asarray(t.start_right, float) + [dx, dy, dz]
    qR = A["right"].ik(sr + arm_offset(cfg, "right"), A["right"].q_start)
    if qR is None: print(sr.tolist(), "no IK"); continue
    steps, info = hardware.plan_goto(cfg, q_home, {"right": qR, "left": qL})
    ok = steps is not None and "staged" not in info
    print(sr.tolist(), "OK " + info if ok else "no: " + (info if isinstance(info, str) else info[0]), flush=True)
    if ok: break

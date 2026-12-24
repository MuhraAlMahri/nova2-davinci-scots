import sys, numpy as np
from nova2scots import config, synthesis, online, plan as planning
from nova2scots.fake import FakeControllers
from nova2scots.robot_io import HardwareRobot
from nova2scots.geometry import arm_offset
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, task, ctrls, log=lambda *x: None); D.prepare(); p = D.start_plan()
print("starts", {a: D.starts[a].tolist() for a in D.starts}); print("q0", {a: np.round(D.q0[a], 4).tolist() for a in D.q0})
from nova2scots.arm import Arm
for a in ("right", "left"):
    A = Arm(cfg, a); off = arm_offset(cfg, a)
    print(a, "check-style q0", np.round(A.ik(D.starts[a] + off, A.q_start), 4).tolist(), "planner Arm same class:", type(D.planner.arm[a]).__name__, D.planner.arm[a] is not None)
    q = A.ik(D.starts[a] + off, A.q_start); print("  FK of it", np.round(A.tip(q) - off, 2).tolist() if hasattr(A, "tip") else None)
A = Arm(cfg, "right"); q = D.q0["right"]
print("right wrist(q)", np.round(A.wrist(q), 3).tolist(), "theta_held", np.round(A.theta_held, 3).tolist())
print("tip with held wrist", np.round(A.tip(q, A.theta_held) - arm_offset(cfg, "right"), 2).tolist())

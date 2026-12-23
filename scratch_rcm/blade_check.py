"""Check: Arm.ik then Arm.tip gives the target; the tip frame is the held blade frame; the shaft passes the port."""
import numpy as np, sys
from nova2scots import config, instrument as ins
from nova2scots.arm import Arm
from nova2scots.vendor import kinematics as kin
from nova2scots.geometry import arm_offset
setup = sys.argv[1] if len(sys.argv) > 1 else "task_setups/wax_layers/params_wax_layers.yaml"
cfg = config.for_task(config.load_setup(setup), "wax_layers")
A = Arm(cfg, "right"); P = A.pivot; off = arm_offset(cfg, "right")
print("blade_R", None if P.blade_R is None else P.blade_R.round(3).tolist())
q = None; worst = [0, 0, 0]
for x in np.arange(305, 360, 5.0):
    for z in (95, 100, 110):
        p = np.array([x, 109.0, z]) + off
        q = A.ik(p, A.q_start if q is None else q)
        if q is None: print("no ik", x, z); continue
        tip = A.tip(q); th = A.wrist(q)
        T4 = kin.flange_pose(q) @ ins.flange_to_tip("right", A.geo, th)
        R4 = A.R_yaw @ T4[:3, :3]
        worst[0] = max(worst[0], np.linalg.norm(tip - p))
        worst[1] = max(worst[1], np.abs(R4 - P.blade_R).max() if P.blade_R is not None else 0)
        worst[2] = max(worst[2], np.linalg.norm(P.lateral(q)))
print("max tip err mm", worst[0], "max blade frame err", worst[1], "max lateral mm", worst[2], "last wrist deg", np.degrees(th).round(1))

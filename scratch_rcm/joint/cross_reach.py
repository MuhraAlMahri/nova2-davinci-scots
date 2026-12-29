# tube across (D 12, y 100, cuts y 84 / 116 at z 73.5, x 248 - 334): where along its work does the knife lose IK or
# go singular, with its port as now and with the best-gap ports
import numpy as np
from nova2scots import config, chains as chm
from nova2scots.arm import Arm
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"), "tube_cut")
A = {a: Arm(cfg, a) for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in A}
p0 = chm.Chains(cfg, A).port["right"].copy()
Am = A["right"]; piv = Am.pivot
def walk(pts):
    piv.port = p0 + off["right"]
    q = Am.ik(np.asarray(pts[0]) + off["right"], Am.q_start)
    if q is None: return "no IK at the start"
    for p in pts:
        q2 = piv.ik(np.asarray(p, float) + off["right"], q)
        if q2 is None: return "IK lost at %s" % np.round(p).tolist()
        if not Am.singularity_ok(q2): return "singular at %s" % np.round(p).tolist()
        q = q2
    return "ok"
for y in (84.0, 116.0):
    for z in (73.5, 95.0):
        pts = [np.array([x, y, z]) for x in np.arange(334.0, 239.0, -2.0)]
        print("port now, y %g z %g, x 334 -> 240:" % (y, z), walk(pts))

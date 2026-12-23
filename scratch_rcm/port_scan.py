"""Scan knife ports (held flat blade): IK continuity + singularity + wrist limits + shafts monitor along the route."""
import numpy as np, itertools, copy
from nova2scots import config, geometry, monitors as mon
from nova2scots.arm import Arm
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
A = Arm(cfg, "right"); off = geometry.arm_offset(cfg, "right"); P = A.pivot
N = Arm(cfg, "left")
qn = N.ik(np.array([350.0, 80, 125]) + geometry.arm_offset(cfg, "left"), N.q_start)
cx, cy = 332.3, 121.6
route = [np.array([300.0, 120, 135])] + [np.array([x, cy - 12, 118]) for x in (321.0,)] \
    + [np.array([321.0, cy - 12, z]) for z in np.arange(118, 97.9, -2)] \
    + [np.array([x, cy - 12, 98]) for x in np.arange(321, 344.1, 1.0)] \
    + [np.array([344.0, cy - 12, z]) for z in np.arange(98, 112.1, 2)]
def shaft_of(Aa, q):
    t, h = Aa.shaft(q); return t - geometry.arm_offset(cfg, Aa.name) * 0, h
def evaluate(port):
    P.port = np.asarray(port, float) + off
    q = None
    for d in (60, 90, 120):
        q0 = P.ik(P.port + d * P.d0, A.q_start)
        if q0 is not None:
            q = P.ik(route[0] + off, q0)
            if q is not None: break
    if q is None: return None
    worst = {"cond": 0, "j5": 999, "j3": 999, "sh": 999}
    prev = route[0]
    for p in route[1:]:
        for f in np.linspace(0.25, 1, 4):
            qq = P.ik(prev + f * (p - prev) + off, q)
            if qq is None or np.abs(qq - q).max() > 12: return ("break", tuple(np.round(prev + f * (p - prev), 1)))
            q = qq
        from nova2scots.vendor import kinematics as kin
        j5 = abs((q[4] + 90) % 180 - 90)
        worst["cond"] = max(worst["cond"], kin.conditioning(q)); worst["j5"] = min(worst["j5"], j5); worst["j3"] = min(worst["j3"], abs(q[2]))
        sr = A.shaft(q); sl = N.shaft(qn)
        r = mon.shafts((sr[0] - off, sr[1] - off), tuple(v - geometry.arm_offset(cfg, "left") for v in sl), cfg)
        worst["sh"] = min(worst["sh"], r.value - r.threshold)
        prev = p
    return {k: round(float(v), 1) for k, v in worst.items()}
res = []
for x, y, z in itertools.product((280, 295, 310, 325), (180, 200, 220), (160, 180, 200)):
    r = evaluate((x, y, z))
    ok = isinstance(r, dict) and r["cond"] <= 60 and r["j5"] >= 10 and r["j3"] >= 15 and r["sh"] >= 4.5
    print((x, y, z), r, "OK" if ok else "", flush=True)

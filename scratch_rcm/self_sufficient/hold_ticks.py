"""At the run's housing-camera holds: measured vs plan position, commanded vs planned speed."""
import numpy as np
from nova2scots import config, clearance as clr
from nova2scots.arm import Arm
from nova2scots.coop import arm_offset
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
d = np.load("results/sim/tube_cut/ticks.npz"); t = d["t"]
A = Arm(cfg, "right"); off = arm_offset(cfg, "right"); q = A.q_start
tau = float(cfg.timing.tau)
def cam(p, u):
    global q
    q = A.ik(p + off, q); tip, end = A.shaft(q)
    c = [x for x in clr.shaft_cases(cfg, (tip - off, end - off), (np.array([0, 0, -500.0]), np.array([0, 0, -499.0])), u, None) if x[0] == "right housing-camera"][0]
    return c[1] - 3.0, c[2]          # (obstacle: 10 limit -> counts 3 less)
th0 = 7 + clr.delay_spread(cfg)
print(" t     | plan: dist  speed  margin | run: dist(pred) |u|max  margin | pos err  along/across")
for i in np.where((t > 17.0) & (t < 19.0))[0][::4]:
    j, k = min(i + 1, len(t) - 1), max(i - 1, 0)
    ur = (d["right_ref"][j] - d["right_ref"][k]) / (t[j] - t[k])
    dp, cp = cam(d["right_ref"][i], ur)
    u = d["right_u"][i]
    pp = d["right_p"][i] + tau * u                       # delay-predicted (approx.)
    dr, cr = cam(pp, u)
    e = d["right_p"][i] - d["right_ref"][i]
    tv = ur / (np.linalg.norm(ur) + 1e-9)
    print(f"{t[i]:6.2f} | {dp:6.1f} {cp:5.1f} {dp - th0 - clr.braking(cp, cfg):6.1f} | {dr:6.1f} {cr:5.1f} {dr - th0 - clr.braking(cr, cfg):6.1f} |"
          f" {np.linalg.norm(e):4.1f}  {e @ tv:5.1f}/{np.linalg.norm(e - (e @ tv) * tv):4.1f}  u_plan {np.round(ur).tolist()} u_cmd {np.round(u).tolist()}")

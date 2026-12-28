# the knife's cut past the holding gripper: real gap vs zone certification
import sys, numpy as np
from nova2scots import config, synthesis, tools, zoned
from nova2scots.arm import Arm
from nova2scots.chains import Chains
from nova2scots.geometry import arm_offset
cfg = config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"); cfg.tasks["tube_cut"]["tool_tip_error"] = 5.5
cfg = config.for_task(cfg, "tube_cut")
arms = {a: Arm(cfg, a) for a in ("right", "left")}; C = Chains(cfg, arms)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
off = {a: arm_offset(cfg, a) for a in ("right", "left")}
mm = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
Z = zoned.ZonedRelative(cfg, tools.threshold(cfg), 2.5, ctrls, off, C, zone_mm=mm, log=print)
g = np.array([294.75, 123.5, 84.25])
for y in np.arange(77.5, 153, 2.5):
    k = np.array([286.0, y, 76.0]); d = k - g
    m = Z.mask(Z.zone(k), d)
    # worst real gap over the zone box with the same d (sampled)
    lo, hi = Z.zone_box(Z.zone(k)); lo -= Z.ov; hi += Z.ov
    P = lo + np.random.default_rng(0).random((20000, 3)) * (hi - lo)
    okR = np.array([ctrls["right"].in_domain(x + off["right"]) for x in P]); P = P[okR]
    okL = np.array([ctrls["left"].in_domain(x - d + off["left"]) for x in P]); P = P[okL]
    gz = C.pair_gap(P, P - d).min() if len(P) else np.inf
    print("y %6.1f real gap %5.1f  zone %d certified %s (stand %s)  worst in zone %5.1f" % (y, C.pair_gap(k, g)[0], Z.zone(k), m.any(), m[np.argmin(np.linalg.norm(Z.ulb + np.stack(np.unravel_index(np.arange(Z.n_u), tuple(Z.usteps), order='F'), 1) * Z.ueta, axis=1))], gz))

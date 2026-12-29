# Tube ACROSS (along x): where both arms are certified (rope_cut ports, the tube_cut joint setup's controllers):
# per y, the x range certified for the knife at the cut depth and for the gripper at the grip height
import numpy as np
from nova2scots import config, synthesis
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_joint.yaml"), "tube_cut")
OFF = {a: arm_offset(cfg, a) for a in ("right", "left")}
C = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
xs = np.arange(230.0, 360.1, 2.5)
for a, z in (("right", 76.0), ("right", 90.0), ("left", 85.0), ("left", 100.0)):
    print("==", a, "z", z)
    for y in (50, 60, 70, 80, 90, 100, 110, 120, 130, 140):
        ok = [x for x in xs if C[a].in_domain(np.array([x, y, z]) + OFF[a])]
        segs = []
        for x in ok:
            if segs and abs(x - segs[-1][1] - 2.5) < 1e-6: segs[-1][1] = x
            else: segs.append([x, x])
        print("  y %3d:" % y, " ".join("%g-%g" % (s, e) for s, e in segs))

"""Shaft-monitor value (knife alone, gripper parked far) along the tube cut lines: housing-camera etc."""
import sys
import numpy as np
from nova2scots import config, synthesis, coop, routes, monitors as mon
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
if len(sys.argv) > 1:
    cfg.rcm.arms.right.port = [float(v) for v in sys.argv[1].split(",")]
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
r, _ = routes.build_routes(cfg, cfg.tasks.tube_cut, ctrls)
P = coop.CoopPlanner(cfg, cfg.tasks.tube_cut, ctrls, r, log=lambda *_: None)
ga = P.arm["left"]; gq = ga.ik(np.array([270., 154, 85]) + P.off["left"], ga.q_start if hasattr(ga, "q_start") else None)
A = P.arm["right"]; q = None
for x, z in ((262, 76), (278, 76), (262, 95)):
    row = []
    for y in range(44, 166, 8):
        qq = A.ik(np.array([x, y, z], float) + P.off["right"], q if q is not None else A.q_start)
        if qq is None:
            row.append("  ik?"); continue
        q = qq
        m = mon.shafts(P.shaft("right", qq), P.shaft("left", gq), cfg)
        nm = "".join(w[:2] for w in m.note.split()[:3])
        row.append(f"{m.value:5.1f}{nm:>7}")
    print(f"x{x} z{z}:", " ".join(row))
print("y:      ", " ".join(f"{y:12d}" for y in range(44, 166, 8)))

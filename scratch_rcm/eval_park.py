"""Shaft-monitor value (as the planner sees it; the cuts score 17) along straight paths from candidate knife parks to the
over points of the cut starts, gripper at the backup point; and the tool gap to the gripper holding the start."""
import numpy as np
from nova2scots import config, synthesis, coop, routes, monitors as mon, tools
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
r, _ = routes.build_routes(cfg, cfg.tasks.tube_cut, ctrls)
P = coop.CoopPlanner(cfg, cfg.tasks.tube_cut, ctrls, r, log=lambda *_: None)
def ik(a, p):
    x = np.array(p, float) + P.off[a]
    return P.arm[a].ik(x, P.arm[a].q_start)
def ok(a, p): return len(ctrls[a].safe_inputs(np.array(p, float) + arm_offset(cfg, a))) > 0
qB, qS = ik("left", [294, 148, 85]), ik("left", [294, 50, 85])
S0 = np.array([294., 50, 85]); T = np.array([294., 130, 155])
for park in ([245, 110, 115], [245, 115, 110], [243, 105, 115], [246, 120, 110]):
    vals = []
    for end in ([286, 46, 95], [302, 46, 95]):
        for t in np.linspace(0, 1, 15):
            p = np.array(park, float) + t * (np.array(end, float) - park)
            q = ik("right", p)
            vals.append(mon.shafts(P.shaft("right", q), P.shaft("left", qB), cfg).value if q is not None else -99)
    qp = ik("right", park)
    gS = tools.gap_pairs(cfg, np.array(park, float), np.array([294., 50, 85]))[0]
    vS = mon.shafts(P.shaft("right", qp), P.shaft("left", qS), cfg).value
    eng = min(np.linalg.norm(S0 + t * (T - S0) - park) for t in np.linspace(0, 1, 50))
    print(park, "tip distance to the pull %.1f (46.2 engages)" % eng, "certified", ok("right", park), "min shaft value on the way in %.1f" % min(vals),
          "| at park vs gripper at start: gap %.1f shaft %.1f" % (gS, vS))

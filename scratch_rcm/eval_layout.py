"""Score tube layouts at tube x = X: housing/shaft margin of the knife along both cut lines (gripper at the other hold),
tool gaps at the holds / handover, the gripper's side path, and certification of every point."""
import sys
import numpy as np
from nova2scots import config, synthesis, coop, routes, monitors as mon, tools
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
r, _ = routes.build_routes(cfg, cfg.tasks.tube_cut, ctrls)
P = coop.CoopPlanner(cfg, cfg.tasks.tube_cut, ctrls, r, log=lambda *_: None)
def ok(a, p): return len(ctrls[a].safe_inputs(np.array(p, float) + arm_offset(cfg, a))) > 0
def gap(k, g): return tools.gap_pairs(cfg, np.array(k, float), np.array(g, float))[0]
qs = {}
def ik(a, p):
    x = np.array(p, float) + P.off[a]
    q = P.arm[a].ik(x, qs.get(a, P.arm[a].q_start))
    if q is None:
        q = P.arm[a].ik(x, P.arm[a].q_start)
    if q is None:
        print("   no IK", a, p)
    if q is not None: qs[a] = q
    return q
def shaftm(k, g):
    qk, qg = ik("right", k), ik("left", g)
    if qk is None or qg is None: return -99.0
    return mon.shafts(P.shaft("right", qk), P.shaft("left", qg), cfg).value
for X in [float(v) for v in sys.argv[1].split(",")]:
    S, B, yh, cz = [X, 54, 85], [X, 154, 85], 94, 76
    lines = (X - 8, X + 8)
    hous = []
    for kx in lines:
        hous.append(min(shaftm([kx, y, cz], B) for y in range(48, yh + 1, 4)))          # front part, gripper at backup
        hous.append(min(shaftm([kx, y, cz], S) for y in range(yh, 161, 4)))             # back part, gripper at start
    hous.append(min(min(shaftm([kx, 48, 95], B), shaftm([kx, 160, 95], S)) for kx in lines))   # lifted out
    gaps = [min(gap([kx, y, cz], B) for kx in lines for y in range(48, yh + 1, 2)),
            min(gap([kx, y, cz], S) for kx in lines for y in range(yh, 161, 2))]
    side = []
    for h in [[X, 54, 90], [X + 45, 68, 90], [X + 45, 140, 90], [X, 154, 90]]:
        side.append(min(gap([kx, yh, cz], h) for kx in lines))
    bad = [("knife", [kx, y, z]) for kx in lines for y in (48, 94, 160) for z in (76, 95) if not ok("right", [kx, y, z])] + \
        [("grip", p) for p in (S, B, [X, 54, 90], [X, 154, 90], [X + 45, 68, 90], [X + 45, 140, 90]) if not ok("left", p)]
    if bad: print("   uncertified:", bad)
    cert = all(ok("right", [kx, y, z]) for kx in lines for y in (48, 94, 160) for z in (76, 95)) and \
        all(ok("left", p) for p in (S, B, [X, 54, 90], [X, 154, 90], [X + 45, 68, 90], [X + 45, 140, 90]))
    print(f"X {X:.0f}: shaft monitor (need >= 11.5) A-front {hous[0]:.1f} A-back {hous[1]:.1f} B-front {hous[2]:.1f} "
          f"B-back {hous[3]:.1f} over {hous[4]:.1f} | gaps front {gaps[0]:.1f} back {gaps[1]:.1f} | side path "
          f"{min(side):.1f} | certified {cert}", flush=True)

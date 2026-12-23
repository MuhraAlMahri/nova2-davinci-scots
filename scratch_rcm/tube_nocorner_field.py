"""At the cut-B stall (no side corners, field ranking): is there a field path for the gripper past the knife, and
where does it go? Then: why does the planner not take it?"""
import copy, numpy as np
from nova2scots import config, synthesis, coop, routes, tools
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.tube_cut)
t.grasp.hop["corners"] = False
t["coop"] = dict(t.coop, field_stride=2)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try:
    P.plan()
except Exception as e:
    print("FAILED", str(e)[:150])
p, s = P.p_now, P.s_now
g, k = p["left"], p["right"]
S = np.array([294.0, 50.0, 85.0])
F = P.fields["left"]
free = P.free_cells("left", p, s)
F.solve(S, free)
print("gripper", g, "knife", k, "field value at gripper", F.value(g[None])[0], "free cells", free.sum(), "of", len(free))
# walk the field downhill from the gripper
x = g.copy(); path = [x.copy()]
for _ in range(80):
    nb = x + np.array([[dx, dy, dz] for dx in (-5, 0, 5) for dy in (-5, 0, 5) for dz in (-5, 0, 5)])
    v = F.value(nb); j = int(np.argmin(v))
    if not np.isfinite(v[j]) or np.allclose(nb[j], x): break
    x = nb[j]; path.append(x.copy())
    if np.linalg.norm(x - S) < 6: break
path = np.array(path)
print("field path (every 4th):", np.round(path[::4], 0).tolist(), "... end", np.round(path[-1], 0).tolist())
gaps = [tools.gap(cfg, k, q) for q in path]
print("tool gap along it: min", round(min(gaps), 1), "monitor need ~27.7, field need", round(P.tip_th + P.c.tip_buffer, 1))
m = [P.monitor_margin(k, q, np.zeros(3), np.zeros(3)) for q in path]
print("monitor margin (both still) along it: min", round(min(m), 1))
# the gripper's candidates now and their pair verdicts
c = P.candidates("left", g, P.q["left"], S, P.R["left"].wp)
print("gripper candidates", len(c), [np.round(u, 0).tolist() for u, *_ in c[:10]])
print("wp", P.R["left"].i, P.R["left"].wp.p, "keep", P.R["left"].wp.keep, "knife wp", P.R["right"].wp.p, "stroke", P.R["right"].wp.stroke)

# is there a path at the pair check's clearance? free cells with the tip threshold raised
from nova2scots import monitors as mon
base_th = P.tip_th
for need in (20.0, 24.0, 27.7, 30.0, 32.0):
    P.tip_th = need
    fr = P.free_cells("left", p, s)
    P.tip_th = base_th
    F.solve(S, fr)
    v = F.value(g[None])[0]
    # where the gripper's certified cells end on the +x side at y 91, z 85-110
    print(f"tip need {need:5.1f} (+pad {F.h*np.sqrt(3)/2:.1f}): free {fr.sum():5d}, field value at gripper {v:.0f}")
xs = F.x
sel = (np.abs(xs[:, 1] - 91) < 3) & (xs[:, 2] > 80) & (xs[:, 2] < 125)
print("gripper certified cells at y~91: x range", xs[sel, 0].min(), xs[sel, 0].max(), "z", xs[sel, 2].min(), xs[sel, 2].max())
for z in (85, 90, 95, 100, 105, 110, 115, 120):
    m = sel & (np.abs(xs[:, 2] - z) < 3)
    if m.any():
        print("  z", z, "x", xs[m, 0].min(), "-", xs[m, 0].max())

print("--- gaps to the knife standing at", k)
for name, q in (("gripper now", g), ("start S", S), ("corner 1", np.array([339., 130, 90])), ("corner 2", np.array([339., 54, 90])),
                ("x339 y91 z90", np.array([339., 91, 90])), ("x339 y91 z110", np.array([339., 91, 110]))):
    print(f"  {name:14s} {np.round(q,0).tolist()}: tools.gap {tools.gap(cfg, k, q):5.1f}  monitor margin (still) {P.monitor_margin(k, q, np.zeros(3), np.zeros(3)):5.1f}")

print("--- field with the monitor's clearance, no pad, own cell and target always free")
gap_all = tools.gap_pairs(cfg, np.broadcast_to(k, F.x.shape), F.x)
for need in (23.2, 25.0, 27.7):
    fr = free.copy() | True
    fr &= gap_all >= need
    v_sh = coop._seg_seg_many(F.x, F.x + P.shaft_v["left"], *s["right"]) - 2 * P.r_shaft
    fr &= v_sh >= P.shaft_th + P.c.shaft_buffer
    for q in (g, S):
        fr[F.nearest(q[None])[0][0]] = True
    F.solve(S, fr)
    v = F.value(g[None])[0]
    if not np.isfinite(v):
        print(f"  need {need}: no path"); continue
    x = g.copy(); path = [x.copy()]
    for _ in range(120):
        nb = x + np.array([[dx, dy, dz] for dx in (-5, 0, 5) for dy in (-5, 0, 5) for dz in (-5, 0, 5)])
        vv = F.value(nb); j = int(np.argmin(vv))
        if not np.isfinite(vv[j]) or np.allclose(nb[j], x): break
        x = nb[j]; path.append(x.copy())
        if np.linalg.norm(x - S) < 6: break
    path = np.array(path)
    gg = [tools.gap(cfg, k, q) for q in path]
    print(f"  need {need}: value {v:.0f}, {len(path)} cells, min gap {min(gg):.1f}, via", np.round(path[::5], 0).tolist())

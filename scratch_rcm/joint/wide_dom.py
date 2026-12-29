# Which tube_cut points are in each arm's certified domain with the moved ports (16 mm held-down setup)? For the
# left start, the nearest certified points around it.
import sys, numpy as np
from nova2scots import config, synthesis
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup(sys.argv[1] if len(sys.argv) > 1 else "scratch_rcm/joint/params_tube_cut_wide.yaml"), "tube_cut")
OFF = {a: arm_offset(cfg, a) for a in ('right', 'left')}
C = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = cfg.tasks["tube_cut"]; g = t["grasp"]
pts = {"left": {"start": t["start_left"], "grip": g["point"], "lift_to": g["lift_to"]},
       "right": {"start": t["start_right"], **{"cut%d" % i: p for i, p in enumerate(t["cut"]["targets"])}}}
for a in pts:
    c = C[a]; print(a, "meta", {k: v for k, v in c.meta.items() if "port" in k or "hash" in k}, "certified", int(np.sum(c.domain)), "of", c.domain.size)
    for n, p in pts[a].items(): print("  ", n, p, bool(c.in_domain(np.array(p, float) + OFF[a])))
c = C["left"]; s = np.array(t["start_left"], float)
G = np.mgrid[-40:41:5, -40:41:5, -30:31:5].reshape(3, -1).T + s
ok = [p for p in G if c.in_domain(p + OFF['left'])]
ok.sort(key=lambda p: np.linalg.norm(p - s)); print("left certified near start:", [np.round(p).tolist() for p in ok[:6]])
y = np.arange(40, 160, 5.0)
for z in (90, 110, 130, 150):
    print("left x 294 z", z, "".join("#" if c.in_domain(np.array([294, yy, z]) + OFF['left']) else "." for yy in y))
print("--- knife certified (right) along depth at the cut lines")
c = C["right"]
for x in (282.0, 306.0):
    for y in (46.0, 100.0, 152.0):
        print("x %g y %g:" % (x, y), " ".join("z%.1f:%s" % (z, "#" if c.in_domain(np.array([x, y, z]) + OFF["right"]) else ".") for z in np.arange(66.0, 80.1, 1.0)))
print("knife cell", c.eta, "lb", c.lb)

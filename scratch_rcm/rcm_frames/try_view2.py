"""Frame of the recorded run: arms posed from the run's tips at time T, camera fitting the planned paths + RCM ports."""
import sys, numpy as np, cv2
import nova2scots  # noqa
from nova2scots import config
from nova2scots.mjscene import Scene, ARMS
from nova2scots.render import Renderer, VIEWS
from nova2scots.arm import Arm
from nova2scots.coop import arm_offset
from nova2scots.clearance import segment_closest
setup, task, out, T = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
cfg = config.for_task(config.load_setup(setup), task)
d = np.load(f"results/sim/{task}/ticks.npz"); t = d["t"]; k = int(np.searchsorted(t, T))
sc = Scene(cfg)
ports = [np.asarray(cfg.rcm.arms[a].port, float) for a in ARMS]
for a, pt in zip(ARMS, ports):
    A = Arm(cfg, a); off = arm_offset(cfg, a); q = A.q_start
    for i in range(0, k + 1, 5):
        q = A.ik(d[f"{a}_p"][i] + off, q)
    sc.set_arm(a, q)
    tip, end = A.shaft(q)
    print(a, "shaft line to port (mm):", round(segment_closest(tip - off, end - off, pt, pt)[0], 2) if True else None)
sc.forward()
pts = np.vstack([d[f"{a}_ref"] for a in ARMS] + ports)
lo, hi = pts.min(0), pts.max(0)
look = (lo + hi) / 2; span = float(np.linalg.norm(hi - lo))
r = Renderer(sc, 1000, 720)
img = r.render((tuple(look), float(sys.argv[5]) * span / 1000 / 2 / np.tan(np.radians(22.5)), VIEWS["task"][2], VIEWS["task"][3]),
               overlays={"keepout_wire"}, paths=[(d[f"{a}_ref"], (1, .6, .6, 1) if a == "right" else (.6, .7, 1, 1)) for a in ARMS],
               spheres=[(p, 7.0, (1, .55, 0, 1)) for p in ports])
cv2.imwrite(out, cv2.cvtColor(img, cv2.COLOR_RGB2BGR)); print("look", look.round(), "span", round(span))

"""Try views that show the RCM ports and the work area (static scene, arms at their start)."""
import sys, numpy as np, cv2
import nova2scots  # noqa (GL backend)
from nova2scots import config
from nova2scots.mjscene import Scene, ARMS
from nova2scots.render import Renderer, VIEWS
from nova2scots.arm import Arm
setup, task, out = sys.argv[1:4]
cfg = config.for_task(config.load_setup(setup), task)
sc = Scene(cfg)
for a in ARMS:
    A = Arm(cfg, a); sc.set_arm(a, np.degrees(A.q_start) if np.max(np.abs(A.q_start)) < 7 else A.q_start)
sc.forward()
ports = [np.asarray(cfg.rcm.arms[a].port, float) for a in ARMS]
tips = [sc.tip(a) for a in ARMS]
pts = np.array(ports + tips)
lo, hi = pts.min(0), pts.max(0)
look = (lo + hi) / 2
span = float(np.linalg.norm(hi - lo))
az, el = VIEWS["task"][2], VIEWS["task"][3]
r = Renderer(sc, 1000, 720)
for f in (1.2, 1.5):
    img = r.render((tuple(look), f * span / 1000 / np.tan(np.radians(22.5)) / 2 * 1.0 + 0.0, az, el),
                   overlays={"keepout_wire"}, spheres=[(p, 3.0, (1, .55, 0, 1)) for p in ports])
    cv2.imwrite(out.replace(".png", f"_{f}.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
print("look", look.round(0), "span", round(span), "ports", [p.tolist() for p in ports], "tips", [np.round(t).tolist() for t in tips])

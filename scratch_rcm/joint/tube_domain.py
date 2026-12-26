# tube_cut: is the knife certified along its cut lines beyond the block's ends (block y 40 - 158)?
import sys, numpy as np
from nova2scots import config, synthesis
from nova2scots.routes import build_routes
cfg = config.for_task(config.load_setup(sys.argv[1]), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
from nova2scots import coop
routes, _ = build_routes(cfg, cfg.tasks["tube_cut"], ctrls)
P = coop.CoopPlanner(cfg, cfg.tasks["tube_cut"], ctrls, routes, lambda *x: None)
off = P.off["right"]
for x in (286.0, 302.0):
    for z in (76.0, 86.0, 96.0):
        row = []
        for y in list(range(26, 50, 2)) + list(range(150, 172, 2)):
            s = P.ctrl["right"].safe_inputs(np.array([x, y, z]) + off)
            row.append(f"{y}:{len(s)}")
        print("x", x, "z", z, " ".join(row))

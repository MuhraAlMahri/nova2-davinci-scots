import copy, sys, numpy as np
from nova2scots import config, synthesis, coop, routes
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks[task])
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try:
    P.plan(); print("plan ok, t", P.trace[-1][0])
except Exception as e: print("stop", str(e)[:300])

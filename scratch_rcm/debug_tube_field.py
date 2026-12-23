"""Plan tube_cut with the cost-to-go fields (coop.field_stride 2) and print the trace."""
import copy, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.tube_cut); t["coop"] = dict(t.coop, field_stride=2)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try:
    P.plan()
except Exception as e:
    print("FAILED", str(e)[:200])
for e in P.events[:20]:
    print("EV", {k: (np.round(v, 1).tolist() if isinstance(v, np.ndarray) else v) for k, v in e.items()})
for i in range(0, len(P.trace), 10):
    tr = P.trace[i]
    print(f"{i/10:5.1f} K {np.round(tr[1]['right'],0).tolist()} N {np.round(tr[1]['left'],0).tolist()}")

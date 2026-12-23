"""Field ranking, knife_back planner: when does the right-of-way swapping start, and why the knife stalls near its start."""
import copy, sys, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("scratch_rcm/self_sufficient/C2/params_wax_back.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
T = float(sys.argv[1])
t = copy.deepcopy(cfg.tasks.wax_layers); t["coop"] = dict(t.coop, field_stride=2, max_s=T)
r, _ = routes.build_routes(cfg, t, ctrls)
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
try: P.plan()
except Exception as e: print("stopped:", str(e)[:140])
ev = [e for e in P.events if e["event"] in ("elect", "flip", "release")]
print("right-of-way events:", len(ev)); [print("  ", e) for e in ev[:8]]
# the knife near its slice start with the right of way: its candidates and field values
best = None
for tr in P.trace:
    if tr[2] and tr[2][0] == "right" and P.R["right"].i == 16:
        d = np.linalg.norm(np.asarray(tr[1]["right"]) - P.R["right"].wp.p)
        if best is None or d < best[0]:
            best = (d, tr)
if best:
    d, tr = best
    print("closest with the right of way: t", tr[0], "knife", tr[1]["right"], "dist", round(d, 1), "nozzle", tr[1]["left"])
k, nl, tg = np.asarray(tr[1]["right"], float), np.asarray(tr[1]["left"], float), P.R["right"].wp.p
F = P.fields["right"]
print(" knife field value at itself", F.value(k[None]) if hasattr(F, "_tree") else "-", "wax_hit at target", bool(P.wax_hit("right", tg[None])[0]),
      "at knife", bool(P.wax_hit("right", k[None])[0]))
# which straight-line cells between knife and target are in the uncut wax?
for f in np.linspace(0, 1, 7):
    x = k + f * (tg - k)
    print("  on the line", np.round(x, 1).tolist(), "wax_hit", bool(P.wax_hit("right", x[None])[0]))

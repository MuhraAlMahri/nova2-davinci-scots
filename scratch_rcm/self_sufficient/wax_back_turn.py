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
for tr in P.trace[-6:]:
    print(" t", tr[0], "knife", tr[1]["right"], "-> tgt", np.round(tr[3]["right"], 1).tolist(), "| nozzle", tr[1]["left"], "-> tgt", np.round(tr[3]["left"], 1).tolist(), "roles", tr[2])
print("events near the end", [e for e in P.events if e["t"] > T - 3][-6:])
k = np.asarray(P.trace[-1][1]["right"], float); tg = np.asarray(P.trace[-1][3]["right"], float)
print("u_prev", P.u_prev["right"], "age", P.u_age["right"], "knife wp i", P.R["right"].i, "dist", np.linalg.norm(k - tg))
c = P.candidates("right", k, P.q["right"], tg, P.R["right"].wp)
F = P.fields["right"]
print("field value at knife", F.value(k[None]), "at target", F.value(tg[None]), "h", F.h, "rank_cost set", P.rank_cost.get("right") is not None)
print("cands", [(np.round(x[0]).tolist(), round(P.rank_of("right", x[1], tg), 1)) for x in c[:10]])

"""Plan wax_layers (knife_back: planner) WITHOUT the wait_clear spot: only the leader rule (closest to its target)."""
import copy, sys, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.wax_layers); t["coop"] = dict(t.coop, elect_on_conflict=True)
r, _ = routes.build_routes(cfg, t, ctrls)
for a in r:
    for wp in r[a][1]:
        wp.wait_clear = False
P = coop.CoopPlanner(cfg, t, ctrls, r, log=print)
try:
    paths, rep = P.plan(); print("OK", rep["duration_s"], {k: rep.get(k) for k in ("leader_s", "leaders_elected")})
except Exception as e:
    print("FAILED", str(e)[:600])
tr = P.trace
print("trace end t", tr[-1][0])
for i in range(max(0, len(tr) - 40), len(tr), 4):
    tt, pos, roles, tg, mt, ms = tr[i]
    print(f"t {tt:6.1f} knife {np.round(pos['right']).tolist()} -> {np.round(tg['right']).tolist()} | nozzle {np.round(pos['left']).tolist()} -> {np.round(tg['left']).tolist()} | m_tip {mt} roles {roles}")
last = max(i for i in range(1, len(tr)) if any(not np.allclose(tr[i][1][a], tr[i-1][1][a]) for a in ("right", "left")))
print("last move t", tr[last][0])
for i in range(max(0, last - 120), last + 30, 6):
    tt, pos, roles, tg, mt, ms = tr[i]
    print(f"t {tt:6.1f} knife {np.round(pos['right']).tolist()} -> {np.round(tg['right']).tolist()} | nozzle {np.round(pos['left']).tolist()} -> {np.round(tg['left']).tolist()} | m_tip {mt} m_sh {ms} roles {roles}")
for e in getattr(P, "events", [])[-15:]: print(e)

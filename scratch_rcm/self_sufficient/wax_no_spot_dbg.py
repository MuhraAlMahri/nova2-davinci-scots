"""Which branch picks the moves at t 42.0-43.3 (no wait spot): patch margins to log the chosen pair's margin."""
import copy, numpy as np
from nova2scots import config, synthesis, coop, routes
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks.wax_layers); t["coop"] = dict(t.coop, max_s=43.4)
r, _ = routes.build_routes(cfg, t, ctrls)
for a in r:
    for wp in r[a][1]: wp.wait_clear = False
P = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None)
orig = P.margins
def m(p, s, u=None):
    out = orig(p, s, u)
    return out
# rest margins of each consecutive trace state and their worst cases
try: P.plan()
except Exception as e: print("FAILED", str(e)[:120])
from nova2scots import clearance as clr
for i in range(len(P.trace)):
    tt, pos, roles, tg, mt, ms = P.trace[i]
    if 42.0 <= tt <= 43.4:
        pr, pl = np.asarray(pos["right"]), np.asarray(pos["left"])
        qr = P.arm["right"].ik(pr + P.off["right"], P.arm["right"].q_start); ql = P.arm["left"].ik(pl + P.off["left"], P.arm["left"].q_start)
        cases = clr.shaft_cases(P.cfg, P.shaft("right", qr), P.shaft("left", ql))
        worst = sorted(cases, key=lambda c: c[1] - P.shaft_th)[:3]
        print(tt, mt, ms, [(n, round(d, 1)) for n, d, _ in worst], "hold certified r/l",
              bool(np.any(np.all(np.abs(P.ctrl["right"].safe_inputs(pr + P.off["right"])) < 1e-9, axis=1))),
              bool(np.any(np.all(np.abs(P.ctrl["left"].safe_inputs(pl + P.off["left"])) < 1e-9, axis=1))))

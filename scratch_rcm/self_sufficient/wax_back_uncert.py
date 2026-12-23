"""Plan wax_layers (knife_back planner) and list where the plan's inputs are not in the safety controller."""
import copy, numpy as np, pickle
from nova2scots import config, synthesis, coop
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/self_sufficient/C2/params_wax_back.yaml"), "wax_layers")
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
paths, rep = coop.coop_paths(cfg, cfg.tasks.wax_layers, log=lambda *x: None, controllers=ctrls)
pickle.dump((paths, rep.get("ranking")), open("scratch_rcm/self_sufficient/C2/wax_back_paths.pkl", "wb"))
print("ranking", rep.get("ranking"), "duration", rep.get("duration_s"))
dt = cfg.timing.delta
for arm, path in paths.items():
    off, ctrl, bad = arm_offset(cfg, arm), ctrls[arm], []
    for k, u in enumerate(path["u"]):
        n = int(round((path["t"][k + 1] - path["t"][k]) / dt)); x = path["p"][k] + off
        for j in range(n):
            safe = ctrl.safe_inputs(x + j * dt * u)
            if not len(safe) or not np.any(np.all(np.isclose(safe, u), axis=1)):
                bad.append((round(path["t"][k] + j * dt, 1), np.round(x + j * dt * u - off, 1).tolist(), np.round(u).tolist(), len(safe)))
    print(arm, "uncertified", len(bad))
    for b in bad[::8]:
        print("  t", b[0], "p", b[1], "u", b[2], "safe inputs there", b[3])

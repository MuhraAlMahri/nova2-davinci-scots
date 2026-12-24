import copy, sys, numpy as np
from nova2scots import config, synthesis, routes
for setup, task in [("task_setups/rope_cut/params_rope_cut.yaml","rope_cut"),("task_setups/tube_cut/params_tube_cut.yaml","tube_cut"),("task_setups/wax_layers/params_wax_layers.yaml","wax_layers")]:
    cfg = config.for_task(config.load_setup(setup), task)
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    t = copy.deepcopy(cfg.tasks[task])
    r, info = routes.build_routes(cfg, t, ctrls)
    print("==", task, info, "ws", cfg.task.workspace)
    for a in ("right","left"):
        st, wps, j = r[a]
        print(a, "start", st, "n", len(wps))
        for w in wps[:400]:
            f = {k: getattr(w,k) for k in ("step","straight","dwell","sync","contact","mark","after","stroke","hold","leave","piece","keep") if getattr(w,k) not in (None, False, 0)}
            tr = "trail" if w.trail is not None else ""
            print("  ", w.p, f, tr, "jaw", w.jaw)

import numpy as np
from nova2scots import config, synthesis, routes
for setup, task in [("task_setups/wax_layers/params_wax_layers.yaml", "wax_layers"),
                    ("task_setups/tube_cut/params_tube_cut.yaml", "tube_cut"),
                    ("task_setups/rope_cut/params_rope_cut.yaml", "rope_cut")]:
    cfg = config.for_task(config.load_setup(setup), task)
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    t = cfg.tasks[task]
    r, _ = routes.build_routes(cfg, t, ctrls)
    print("##", task)
    for a in ("right", "left"):
        st, wps, _ = r[a]
        print(" ", a, "start", np.round(st).astype(int).tolist())
        for i, w in enumerate(wps):
            tags = [k for k in ("contact", "straight") if getattr(w, k, False)]
            for k in ("mark", "after", "sync", "piece"):
                v = getattr(w, k, None)
                if v not in (None, False): tags.append(f"{k}={v}")
            if getattr(w, "hold", None) is not None: tags.append("hold")
            if getattr(w, "jaw", None) is not None: tags.append(f"jaw={w.jaw}")
            if getattr(w, "stroke", None) is not None: tags.append("stroke")
            print(f"    {i:2d} {np.round(w.p).astype(int).tolist()} {' '.join(tags)}")

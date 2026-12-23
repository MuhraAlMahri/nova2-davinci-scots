"""Plan wax_layers with overrides of task.layers (key=value ...), print the elections, plan length and following.
Usage: python plan_variant.py tag key=value ... (trace saved to scratch_rcm/plan_trace_<tag>.npz)"""
import sys, subprocess
import numpy as np
from nova2scots import config, synthesis, coop
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
tag = sys.argv[1]
for kv in sys.argv[2:]:
    k, v = kv.split("=")
    if k == "wax_y":                                   # move the wax (and its stand) to this centre y
        cfg.task.wax.center_xy = [float(cfg.task.wax.center_xy[0]), float(v)]
        continue
    cfg.tasks.wax_layers.layers[k] = float(v) if v.replace(".", "").replace("-", "").isdigit() else v
from nova2scots import routes
task = cfg.tasks.wax_layers
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
r, _ = routes.build_routes(cfg, task, ctrls)
P = coop.CoopPlanner(cfg, task, ctrls, r, log=lambda *_: None)
try:
    paths, rep = P.plan()
    ok = "done"
except Exception as e:
    ok = f"FAILED: {e}"
tr = P.trace
np.savez(f"scratch_rcm/plan_trace_{tag}.npz", K=np.array([x[1]["right"] for x in tr]), N=np.array([x[1]["left"] for x in tr]))
el = [e for e in P.events if e["event"] == "elect"]
print(f"[{tag}] {' '.join(sys.argv[2:])}: {ok}, plan {len(tr)*0.1:.1f} s, elections {len(el)} at {[e['t'] for e in el]}")
print(f"[{tag}]", subprocess.run([sys.executable, "scratch_rcm/follow_metric.py", f"scratch_rcm/plan_trace_{tag}.npz"],
                                 capture_output=True, text=True).stdout.strip())
# the runtime tool-spacing monitor along the plan (tips + commands from the trace): where would it hold?
from nova2scots import monitors as mon
K = np.array([x[1]["right"] for x in tr], float); N = np.array([x[1]["left"] for x in tr], float)
uK, uN = np.diff(K, axis=0) / 0.1, np.diff(N, axis=0) / 0.1
bad = [i for i in range(len(uK)) if mon.tip_separation(K[i], N[i], cfg, uK[i], uN[i]).ok is False]
print(f"[{tag}] monitor would hold at {len(bad)} plan steps: t {[round(i * 0.1, 1) for i in bad][:30]}")
for e in P.events[-8:]:
    print(f"[{tag}] event", {k: (np.round(v, 1).tolist() if isinstance(v, np.ndarray) else v) for k, v in e.items()})
r = P.R
for a in ("right", "left"):
    w = r[a].wp if not r[a].done else None
    print(f"[{tag}] {a} at point {r[a].i}: {None if w is None else (w.p.tolist(), w.sync, w.mark, w.after, w.contact)}; reached {sorted(r[a].reached)[-6:]}")

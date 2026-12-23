import sys, numpy as np
d = np.load(f"results/sim/{sys.argv[1]}/ticks.npz"); t = d["t"]
for a in ("right", "left"):
    for k in ("ref", "p"):
        x = d[f"{a}_{k}"]; v = np.linalg.norm(np.diff(x, axis=0), axis=1) / np.diff(t)
        print(f"{sys.argv[1]} {a} {'plan' if k == 'ref' else 'executed'} tip speed: max {v.max():.1f} mm/s, 99th pct {np.percentile(v, 99):.1f}")

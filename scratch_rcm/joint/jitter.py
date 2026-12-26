# how often the commanded move changes / an axis reverses between two 0.1 s steps, and the measured tip speed
import sys, numpy as np
for f in sys.argv[1:]:
    d = np.load(f, allow_pickle=True); T = d["t"]; dt = np.median(np.diff(T)); k = max(1, int(round(0.1 / dt)))
    for a in ("right", "left"):
        us = d[a + "_u"][::k]; du = np.abs(np.diff(us, axis=0)).max(axis=1); mv = np.linalg.norm(us, axis=1)[:-1] > 0.1
        flips = ((us[:-1] * us[1:]) < -1e-6).any(axis=1); v = np.linalg.norm(np.diff(d[a + "_p"], axis=0), axis=1) / dt
        print(f"{f.split('/')[-2]:18s} {a:5s} changed {100 * (du[mv] > 1e-6).mean():4.0f}% reversed {100 * flips[mv].mean():4.1f}% tip p99 {np.percentile(v, 99):5.1f} max {v.max():5.1f} mm/s")

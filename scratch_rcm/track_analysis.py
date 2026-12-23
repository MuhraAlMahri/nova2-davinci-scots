"""Where does the tracking error come from? From a run's ticks.npz: error along / across the plan's motion, and
whether the command was at the speed cap (no room for correction) or changed by the filter."""
import sys, numpy as np
d = np.load(sys.argv[1]); t = d["t"]
for a in ("right", "left"):
    ref, p, uN, u = d[f"{a}_ref"], d[f"{a}_p"], d[f"{a}_uN"], d[f"{a}_u"]
    e = ref - p; en = np.linalg.norm(e, axis=1)
    v = np.gradient(ref, t, axis=0); sp = np.linalg.norm(v, axis=1)
    vh = np.where(sp[:, None] > 1, v / np.maximum(sp, 1e-9)[:, None], 0)
    along = np.sum(e * vh, axis=1); across = np.linalg.norm(e - along[:, None] * vh, axis=1)
    mv = sp > 5
    capped = np.linalg.norm(uN, axis=1) > 29.5
    big = en > 4
    print(f"{a}: err p50 {np.median(en):.1f} p95 {np.percentile(en,95):.1f} max {en.max():.1f} mm")
    print(f"   while moving: along-track |e| p95 {np.percentile(np.abs(along[mv]),95):.1f}, across p95 {np.percentile(across[mv],95):.1f}")
    print(f"   ticks with err > 4 mm: {big.sum()} ; of those command at the 30 mm/s cap: {np.sum(big & capped)}, "
          f"filter changed it: {np.sum(big & (np.linalg.norm(uN - u, axis=1) > 1))}")
    print(f"   |u - uN| while moving p50 {np.median(np.linalg.norm(uN-u,axis=1)[mv]):.1f} p95 {np.percentile(np.linalg.norm(uN-u,axis=1)[mv],95):.1f} mm/s; plan speed p95 {np.percentile(sp,95):.1f}")
    i = int(np.argmax(en)); print(f"   worst at t {t[i]:.2f}: ref {np.round(ref[i],1).tolist()} p {np.round(p[i],1).tolist()} uN {np.round(uN[i],1).tolist()} u {np.round(u[i],1).tolist()} plan v {np.round(v[i],1).tolist()}")

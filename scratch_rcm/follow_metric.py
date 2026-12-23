"""How closely the nozzle follows the blade: per slice (knife on a layer's lower face, over the wax, moving +y), the
share of time the nozzle sweeps that layer behind it (over the wax, -y of the blade) and how far behind.
Usage: python follow_metric.py plan_trace.npz | ticks.npz"""
import sys
import numpy as np
d = np.load(sys.argv[1])
K, N = (d["K"], d["N"]) if "K" in d else (d["right_p"], d["left_p"])
dt = 0.1 if "K" in d else float(np.median(np.diff(d["t"])))
cx, cy, R = 330.0, 121.6, 40.0
faces = [104.0, 102.0, 100.0]
tot = fol = 0
near = []
inw = np.hypot(N[:, 0] - cx, N[:, 1] - cy) < R
for z0 in faces:
    slicing = (np.abs(K[:, 2] - z0) < 1.6) & (K[:, 1] > cy - R) & (K[:, 1] < cy + R)
    behind = inw & (np.abs(N[:, 2] - (z0 + 4.0)) < 1.0) & (N[:, 1] < K[:, 1])
    tot += slicing.sum(); fol += (slicing & behind).sum()
    near += list((K[:, 1] - N[:, 1])[slicing & behind])
print(f"slicing {tot*dt:.1f} s; nozzle sweeping behind the blade {fol*dt:.1f} s ({100*fol/max(tot,1):.0f}%)"
      + (f"; behind by {np.min(near):.1f} mm at closest, median {np.median(near):.1f}" if near else ""))

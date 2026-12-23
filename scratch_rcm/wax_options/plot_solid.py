import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
d = np.load("results/sim/wax_layers/ticks.npz")
t, k, v = d["t"], d["right_ref"], d["left_ref"]
cx, cy, R = 330.0, 136.6, 40.0
fig, (a1, a2) = plt.subplots(1, 2, figsize=(15, 6.5), gridspec_kw={"width_ratios": [1, 1.25]})
a1.add_patch(Circle((cx, cy), R, fc="#f3e2a9", ec="#b8962e"))
for x in (290, 310, 330, 350, 370):
    a1.axvline(x, color="#b8962e", lw=0.5, ls=":")
a1.plot(k[:, 0], k[:, 1], color="#c0392b", lw=0.8, label="knife tip (planned by SCOTS)")
a1.plot(v[:, 0], v[:, 1], color="#1f6fb2", lw=0.8, label="nozzle tip")
a1.set_aspect("equal"); a1.set_xlim(270, 440); a1.set_ylim(50, 210); a1.legend(loc="upper right", fontsize=8)
a1.set_title("Top view, whole run"); a1.set_xlabel("x (mm)"); a1.set_ylabel("y (mm)")
# side view: knife on strip 1 (x near 313) for the 3 layers
for i, (z0, z1) in enumerate([(104, 106), (102, 104), (100, 102)]):
    a2.add_patch(Rectangle((cy - R, z0), 2 * R, z1 - z0, fc=["#e8c95a", "#f3e2a9", "#f7eccb"][i], ec="#b8962e", lw=0.6))
a2.add_patch(Rectangle((cy - R, 90), 2 * R, 10, fc="#ddd", ec="#999"))
m = np.abs(k[:, 0] - 313) < 1.5
seg = np.split(np.where(m)[0], np.where(np.diff(np.where(m)[0]) > 1)[0] + 1)
for s in seg:
    if len(s) > 5:
        a2.plot(k[s, 1], k[s, 2], color="#c0392b", lw=1.2)
old = np.array([[91, 112], [91, 104], [183, 104], [191, 112]])
a2.scatter(old[[0, 3], 0], old[[0, 3], 1], s=90, facecolors="none", edgecolors="k", lw=1.5, zorder=5)
a2.annotate("old K1 (removed)", (91, 112), xytext=(8, 10), textcoords="offset points", fontsize=9)
a2.annotate("old K4 (removed)", (191, 112), xytext=(-40, 14), textcoords="offset points", fontsize=9)
a2.scatter([91, 183], [104, 104], s=70, color="#c0392b", zorder=6)
a2.annotate("slice start", (91, 104), xytext=(-10, -16), textcoords="offset points", fontsize=9, color="#c0392b")
a2.annotate("slice end", (183, 104), xytext=(-10, -16), textcoords="offset points", fontsize=9, color="#c0392b")
a2.set_xlim(70, 215); a2.set_ylim(88, 145); a2.set_xlabel("y (mm), along the cut"); a2.set_ylabel("z (mm)")
a2.set_title("Side view: the knife's path on strip 1 (x 313), all 3 layers")
fig.suptitle("wax_solid: knife target points = slice start + end (+ way back around); SCOTS chose the rest", weight="bold")
fig.tight_layout(); fig.savefig("scratch_rcm/wax_options/C_solid_wax_paths.png", dpi=120)

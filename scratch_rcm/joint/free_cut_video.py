# top + side view clip of one slice from the free_cut model trace: knife, nozzle, the straight cut line, the 20 mm gap
import sys, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
from matplotlib.patches import Circle, Rectangle
d = np.load(sys.argv[1]); piece = int(sys.argv[2]); out = sys.argv[3]
T = d["trace"]; ax_s = int(d["ax"]); C, R = d["C"], float(d["R"])
idx = np.where(T[:, 6] == piece)[0]; i0, i1 = max(idx[0] - 100, 0), min(idx[-1] + 50, len(T) - 1)
A, B = T[idx[0], 7:10], T[idx[0], 10:13]
li, k = d["pieces"][piece]; lo, hi = d["strips"][k]; z0, z1 = d["layers"][li]
fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 6.5))
a1.set_title("Top view (x, y) mm"); a2.set_title("Side view (y, z) mm")
a1.add_patch(Circle(C, R, fc="#f3e3b0", ec="k"))
for s0, s1 in d["strips"]:
    for v in (s0, s1): (a1.axvline if ax_s == 0 else a1.axhline)(v, color="#b89b4a", lw=0.6)
(a1.axvspan if ax_s == 0 else a1.axhspan)(lo, hi, color="#e0a030", alpha=0.5, label="strip being cut")
a1.plot([A[0], B[0]], [A[1], B[1]], "g--", lw=2, label="straight cut line (start -> end)")
a1.plot(*A[:2], "g^", ms=10); a1.plot(*B[:2], "gs", ms=10)
a2.add_patch(Rectangle((C[1] - R, z0), 2 * R, z1 - z0, fc="#e0a030", alpha=0.5))
a2.add_patch(Rectangle((C[1] - R, z0 - 30), 2 * R, 30, fc="#f3e3b0", ec="k"))
a2.plot([A[1], B[1]], [A[2], B[2]], "g--", lw=2)
kt1, = a1.plot([], [], "r-", lw=1.5); nt1, = a1.plot([], [], "b-", lw=1.5)
k1, = a1.plot([], [], "ro", ms=9, label="knife tip"); n1, = a1.plot([], [], "bo", ms=9, label="nozzle tip")
ring = Circle((0, 0), 20, fc="none", ec="b", ls=":", label="20 mm around the nozzle"); a1.add_patch(ring)
kt2, = a2.plot([], [], "r-", lw=1.5); nt2, = a2.plot([], [], "b-", lw=1.5)
k2, = a2.plot([], [], "ro", ms=9); n2, = a2.plot([], [], "bo", ms=9)
a1.set_xlim(C[0] - R - 30, C[0] + R + 30); a1.set_ylim(C[1] - R - 30, C[1] + R + 30); a1.set_aspect("equal"); a1.legend(loc="upper left", fontsize=8)
a2.set_xlim(C[1] - R - 30, C[1] + R + 30); a2.set_ylim(z0 - 20, z1 + 40); a2.set_aspect("equal")
txt = fig.suptitle("")
fr = list(range(i0, i1 + 1, 3))
def draw(i):
    K, N = T[i0:i + 1, 0:3], T[i0:i + 1, 3:6]
    kt1.set_data(K[:, 0], K[:, 1]); nt1.set_data(N[:, 0], N[:, 1]); k1.set_data([K[-1, 0]], [K[-1, 1]]); n1.set_data([N[-1, 0]], [N[-1, 1]])
    ring.center = (N[-1, 0], N[-1, 1])
    kt2.set_data(K[:, 1], K[:, 2]); nt2.set_data(N[:, 1], N[:, 2]); k2.set_data([K[-1, 1]], [K[-1, 2]]); n2.set_data([N[-1, 1]], [N[-1, 2]])
    txt.set_text(f"wax slice {piece}   t = {i * 0.1:.1f} s   {'KNIFE SLICING' if T[i, 6] == piece else 'before / after the slice'}   tips {np.linalg.norm(K[-1] - N[-1]):.0f} mm apart")
FuncAnimation(fig, draw, frames=fr).save(out, writer=FFMpegWriter(fps=20))
print("saved", out, len(fr), "frames")

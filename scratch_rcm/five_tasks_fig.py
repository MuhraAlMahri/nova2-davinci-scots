# The five proposed tasks (2026-12-30): simple schematic, few words -> scratch_rcm/five_tasks.png
# red = knife path, blue = gripper path, numbers = order
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch, Polygon

SIL, SILE = "#d6ecf5", "#5b9bb5"
WAX, WAXE = "#f6dc7a", "#c9a227"
BONE, BONEE = "#efe3cf", "#a08a66"
K, G = "#d62728", "#1f77b4"


def arr(ax, pts, c, lw=3, ls="-"):
    pts = [np.asarray(p, float) for p in pts]
    for a, b in zip(pts[:-2], pts[1:-1]):
        ax.plot(*zip(a, b), color=c, lw=lw, ls=ls, solid_capstyle="round")
    ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle="-|>", mutation_scale=22, color=c, lw=lw, linestyle=ls))


def num(ax, p, n, c):
    ax.add_patch(Circle(p, 0.32, fc="white", ec=c, lw=2, zorder=5))
    ax.text(*p, str(n), color=c, ha="center", va="center", fontsize=12, fontweight="bold", zorder=6)


def setup(ax, title, view):
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title(title, fontsize=15, fontweight="bold")
    ax.text(0.5, -0.02, view, transform=ax.transAxes, ha="center", va="top", fontsize=11, color="gray")


x = np.linspace(0, 10, 300)
bone = 2.0 + 1.4 * np.exp(-((x - 3.0) / 1.8) ** 2) + 1.4 * np.exp(-((x - 7.0) / 1.8) ** 2)

fig, axs = plt.subplots(2, 3, figsize=(18, 11.5))
axs = axs.ravel()

# 1 band release (rope_cut): a U-shaped rope in the silicone, its two ends sticking up; the gripper holds one end and
# draws it up and back, the knife cuts along the rope from that end to the other
ax = axs[0]
ax.add_patch(Rectangle((0, 0), 10, 4, fc=SIL, ec=SILE, lw=2))
ax.plot([8, 8, 2, 2], [6.0, 2.0, 2.0, 6.0], color="#8c564b", lw=6, solid_joinstyle="round")
arr(ax, [(8.2, 6.3), (6.8, 7.8)], G); num(ax, (8.5, 7.6), 1, G)
arr(ax, [(7.6, 2.6), (2.4, 2.6)], K); num(ax, (8.6, 2.6), 2, K)
ax.set_xlim(-0.5, 10.5); ax.set_ylim(-0.5, 8.5)
setup(ax, "1  Dissection under traction", "side view")

# 2 vessel mobilisation: two cuts beside the tube, gripper regrasps, then lifts
ax = axs[1]
ax.add_patch(Rectangle((0, 0), 10, 10, fc=SIL, ec=SILE, lw=2))
ax.add_patch(Rectangle((4.2, 1), 1.6, 8, fc="#f4a261", ec="#b5651d", lw=2))
ax.add_patch(Circle((5, 1.4), 0.5, fc="none", ec=G, lw=3)); num(ax, (6.2, 1.4), 1, G)
arr(ax, [(2.5, 0.7), (2.5, 9.3)], K); num(ax, (1.7, 5), 2, K)
arr(ax, [(5, 2.1), (5, 8.0)], G, ls="--"); num(ax, (6.2, 8.6), 3, G)
ax.add_patch(Circle((5, 8.6), 0.5, fc="none", ec=G, lw=3))
arr(ax, [(7.5, 9.3), (7.5, 0.7)], K); num(ax, (8.3, 5), 4, K)
ax.text(5, 10.6, "5  gripper back to 1, lifts", color=G, ha="center", fontsize=11)
ax.set_xlim(-0.5, 10.5); ax.set_ylim(-0.5, 11.3)
setup(ax, "2  Vessel mobilisation", "top view")

# 3 margin excision: knife cuts a square around the lesion, gripper lifts it, knife cuts under it
ax = axs[2]
ax.add_patch(Rectangle((0, 5.2), 10, 4.8, fc=SIL, ec=SILE, lw=2))
ax.add_patch(Circle((5, 7.6), 0.8, fc="#9b5de5", alpha=0.6, ec="none"))
arr(ax, [(3, 6), (7, 6), (7, 9.2), (3, 9.2), (3, 6.4)], K); num(ax, (2.3, 6), 1, K)
ax.add_patch(Rectangle((0, 0), 10, 3.2, fc=SIL, ec=SILE, lw=2))
ax.add_patch(Polygon([(3, 3.2), (7, 3.2), (7, 1.6), (3, 1.6)], fc="#e3d2f5", ec="#7b4bb5", lw=2))
arr(ax, [(6.4, 3.4), (7.2, 4.6)], G); num(ax, (7.9, 4.5), 2, G)
arr(ax, [(1.5, 1.6), (6.8, 1.6)], K); num(ax, (1.0, 1.6), 3, K)
ax.text(10.3, 7.6, "top", fontsize=11, color="gray", va="center"); ax.text(10.3, 1.6, "side", fontsize=11, color="gray", va="center")
ax.set_xlim(-0.5, 11.3); ax.set_ylim(-0.5, 10.5)
setup(ax, "3  Margin excision", "")

# 4 coarse removal: knife slices the wax off in layers, stops above the bone
ax = axs[3]
ax.fill_between(x, 0, bone, color=BONE, ec=BONEE, lw=2)
ax.fill_between(x, bone, 6.0, color=WAX, ec=WAXE, lw=1)
for i, z in enumerate((5.5, 4.7), 1):
    arr(ax, [(0.6, z), (9.4, z)], K); num(ax, (0.2, z), i, K)
ax.plot(x, bone + 0.6, color="k", ls=":", lw=2)
ax.set_xlim(-0.5, 10.5); ax.set_ylim(-0.3, 7.0)
setup(ax, "4  Coarse removal", "side view")

# 5 defect clean-up: knife cuts a ring straight down to the bone around the damaged spot, then
# scrapes the wax inside the ring off; the gripper takes the loose piece away
ax = axs[4]
ax.add_patch(Rectangle((0, 5.6), 10, 4.4, fc=WAX, ec=WAXE, lw=2))
ax.add_patch(Circle((5, 7.8), 1.0, fc="#b07a2a", alpha=0.45, ec="none"))
t = np.linspace(0.15, 2 * np.pi - 0.15, 60)
ring = np.c_[5 + 1.6 * np.cos(t), 7.8 + 1.6 * np.sin(t)]
arr(ax, list(ring[::6]) + [ring[-1]], K); num(ax, (7.2, 9.3), 1, K)
bx = np.linspace(0, 10, 200); bb = np.full_like(bx, 1.2) + 0.5 * np.exp(-((bx - 5) / 2.5) ** 2)
ax.fill_between(bx, 0, bb, color=BONE, ec=BONEE, lw=2)
inside = (bx > 3.4) & (bx < 6.6)
ax.fill_between(bx, bb, bb + 1.6, where=~inside, color=WAX, ec=WAXE)
for xx in (3.4, 6.6):
    ax.plot([xx, xx], [np.interp(xx, bx, bb), np.interp(xx, bx, bb) + 1.6], color=K, lw=4)
arr(ax, [(3.7, np.interp(4, bx, bb) + 0.25), (6.3, np.interp(6, bx, bb) + 0.25)], K); num(ax, (2.6, 2.1), 2, K)
arr(ax, [(5, 3.6), (5, 4.9)], G); num(ax, (5.8, 4.4), 3, G)
ax.text(10.3, 7.8, "top", fontsize=11, color="gray", va="center"); ax.text(10.3, 1.8, "side", fontsize=11, color="gray", va="center")
ax.set_xlim(-0.5, 11.3); ax.set_ylim(-0.3, 10.5)
setup(ax, "5  Defect clean-up", "")

# legend
ax = axs[5]; ax.axis("off")
items = [(SIL, SILE, "silicone"), ("#f4a261", "#b5651d", "tube (vessel)"), (WAX, WAXE, "wax (cartilage)"),
         (BONE, BONEE, "printed knee (bone)")]
for i, (fc, ec, t_) in enumerate(items):
    ax.add_patch(Rectangle((0.08, 0.78 - i * 0.11), 0.09, 0.06, fc=fc, ec=ec, lw=2, transform=ax.transAxes))
    ax.text(0.22, 0.81 - i * 0.11, t_, fontsize=15, va="center", transform=ax.transAxes)
ax.plot([0.08, 0.17], [0.30, 0.30], color=K, lw=5, transform=ax.transAxes); ax.text(0.22, 0.30, "knife", fontsize=15, va="center", transform=ax.transAxes)
ax.plot([0.08, 0.17], [0.19, 0.19], color=G, lw=5, transform=ax.transAxes); ax.text(0.22, 0.19, "gripper", fontsize=15, va="center", transform=ax.transAxes)
ax.add_patch(Circle((0.125, 0.08), 0.03, fc="white", ec="k", lw=2, transform=ax.transAxes))
ax.text(0.125, 0.08, "1", ha="center", va="center", fontsize=12, fontweight="bold", transform=ax.transAxes)
ax.text(0.22, 0.08, "order of the moves", fontsize=15, va="center", transform=ax.transAxes)

fig.tight_layout(h_pad=3)
fig.savefig(__file__.replace("_fig.py", ".png"), dpi=120)
print("saved")

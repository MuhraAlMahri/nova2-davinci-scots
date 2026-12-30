# The five proposed tasks (2026-12-30): schematic figure -> scratch_rcm/five_tasks.png
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch, Polygon, Ellipse

SIL, SILE = "#cfe8f3", "#5b9bb5"
WAX, WAXE = "#f6dc7a", "#c9a227"
BONE, BONEE = "#efe3cf", "#a08a66"
KNIFE, GRIP = "#d62728", "#1f77b4"


def arrow(ax, a, b, c, lw=2.2, ms=16, ls="-"):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=ms, color=c, lw=lw, linestyle=ls))


def knife(ax, tip, ang=60, L=2.2, lab=True):
    d = np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
    p = np.array(tip) + d * L
    ax.plot([tip[0], p[0]], [tip[1], p[1]], color=KNIFE, lw=4, solid_capstyle="round")
    ax.add_patch(Polygon([tip, np.array(tip) + d * 0.6 + [0.12, -0.05], np.array(tip) + d * 0.6 - [0.12, -0.05]], color=KNIFE))
    if lab:
        ax.text(p[0] + 0.1, p[1], "knife", color=KNIFE, fontsize=10, va="center")


def gripper(ax, tip, ang=120, L=2.2, lab=True):
    d = np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang))])
    p = np.array(tip) + d * L
    ax.plot([tip[0], p[0]], [tip[1], p[1]], color=GRIP, lw=4, solid_capstyle="round")
    n = np.array([-d[1], d[0]]) * 0.18
    for s in (1, -1):
        ax.plot([tip[0] + s * n[0], tip[0] + s * n[0] + d[0] * 0.5], [tip[1] + s * n[1], tip[1] + s * n[1] + d[1] * 0.5], color=GRIP, lw=2.5)
    if lab:
        ax.text(p[0] - 0.1, p[1], "gripper", color=GRIP, fontsize=10, va="center", ha="right")


def frame(ax, title, sub, view):
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title(title, fontsize=13, fontweight="bold", loc="left")
    ax.text(0.0, -0.04, sub, transform=ax.transAxes, fontsize=9.5, va="top", wrap=True)
    ax.text(1.0, 1.0, view, transform=ax.transAxes, fontsize=9, ha="right", va="bottom", color="gray")


fig, axs = plt.subplots(2, 3, figsize=(18, 11.5))
axs = axs.ravel()

# 1 band release (rope_cut)
ax = axs[0]
ax.add_patch(Rectangle((0, 0), 8, 2, fc=SIL, ec=SILE, lw=1.5)); ax.text(0.2, 0.3, "silicone", color=SILE)
xs = np.linspace(4, 4.8, 30); ax.plot(np.r_[4, 4.2, 4.6, 5.0], np.r_[2, 3.2, 4.3, 5.2], color="#8c564b", lw=5)
ax.text(3.0, 3.6, "band", color="#8c564b", fontsize=10)
gripper(ax, (5.0, 5.2), ang=60); arrow(ax, (5.4, 5.6), (6.2, 6.4), GRIP)
ax.text(6.3, 6.5, "counter-traction", color=GRIP, fontsize=9)
knife(ax, (4.45, 3.9), ang=150, L=2.6, lab=False); ax.text(1.4, 5.4, "knife", color=KNIFE)
arrow(ax, (3.2, 3.2), (5.6, 4.4), KNIFE, ls="--"); ax.text(5.7, 3.7, "cut across", color=KNIFE, fontsize=9)
ax.set_xlim(-0.5, 9); ax.set_ylim(-0.5, 7.5)
frame(ax, "1  Band release under counter-traction", "rope_cut (existing). Adhesiolysis: the gripper pulls the band\ntaut, the knife cuts across it. Challenge: the arms are coupled\nthrough the tissue; sudden release when it parts.", "silicone, side view")

# 2 vessel mobilisation (tube_cut)
ax = axs[1]
ax.add_patch(Rectangle((0, 0), 7.4, 11.8, fc=SIL, ec=SILE, lw=1.5))
ax.add_patch(Rectangle((2.8, 0.8), 1.8, 10.2, fc="#f4a261", ec="#b5651d", lw=1.5)); ax.text(3.05, 5.5, "vessel", rotation=90, fontsize=10)
for x, lab, up in ((0.8, "cut A", True), (6.6, "cut B", False)):
    ax.plot([x, x], [0.6, 11.2], color=KNIFE, lw=2.5)
    arrow(ax, (x, 3 if up else 9), (x, 7 if up else 5), KNIFE)
    ax.text(x + (0.25 if up else -1.4), 9.8, lab, color=KNIFE, fontsize=10)
for (y, lab) in ((1.0, "hold 1 (S)"), (10.8, "hold 2 (backup)")):
    ax.add_patch(Circle((3.7, y), 0.45, fc="none", ec=GRIP, lw=2.5)); ax.text(4.4, y - 0.2, lab, color=GRIP, fontsize=9)
arrow(ax, (3.7, 1.6), (3.7, 10.1), GRIP, ls=":", lw=1.5); ax.text(4.2, 6.6, "regrasp\nfor cut B", color=GRIP, fontsize=9)
ax.text(8.0, 1.0, "after both cuts:\nback to S, lift", color=GRIP, fontsize=9)
ax.set_xlim(-0.5, 11); ax.set_ylim(-0.5, 12.3)
frame(ax, "2  Vessel mobilisation", "tube_cut (existing). Circumferential mobilisation: cut along both\nsides of a held-down vessel, one regrasp, then lift it free.\nChallenge: tools 8 mm apart, a handover mid-task.", "silicone, top view")

# 3 margin excision (new)
ax = axs[2]
ax.add_patch(Rectangle((0, 4.2), 9, 4.6, fc=SIL, ec=SILE, lw=1.5))
sq = [(2.5, 5.0), (6.5, 5.0), (6.5, 8.2), (2.5, 8.2)]
for i in range(4):
    a, b = np.array(sq[i]), np.array(sq[(i + 1) % 4])
    ax.plot(*zip(a, b), color=KNIFE, lw=2.5); m = (a + b) / 2
    ax.text(*(m + (m - [4.5, 6.6]) * 0.18), str(i + 1), color=KNIFE, fontsize=11, ha="center", va="center", fontweight="bold")
ax.add_patch(Circle((4.5, 6.6), 0.7, fc="#9b5de5", ec="none", alpha=0.6)); ax.text(4.5, 6.6, "lesion", ha="center", va="center", fontsize=9, color="white")
ax.text(0.2, 9.0, "top: 4 vertical cuts around it (the margin)", fontsize=9)
# side inset
ax.add_patch(Rectangle((0, 0), 9, 2.4, fc=SIL, ec=SILE, lw=1.5))
ax.add_patch(Polygon([(2.8, 2.4), (6.2, 2.4), (6.2, 1.3), (3.4, 1.0)], fc="#d9c2f0", ec="#7b4bb5", lw=1.5))
gripper(ax, (5.8, 2.6), ang=70, L=1.4, lab=False); arrow(ax, (6.1, 3.0), (6.6, 3.7), GRIP); ax.text(6.7, 3.6, "lift", color=GRIP, fontsize=9)
knife(ax, (3.6, 1.05), ang=160, L=2.2, lab=False); arrow(ax, (2.0, 0.7), (5.2, 0.95), KNIFE, ls="--")
ax.text(0.2, -0.45, "side: gripper lifts the specimen, knife undercuts", fontsize=9)
ax.set_xlim(-0.5, 9.5); ax.set_ylim(-1, 9.6)
frame(ax, "3  Margin excision of a lesion  (NEW)", "Cold margin / polygonal excision: square perimeter to depth,\nthen traction-lift and undercut. Challenge: corners, and the\nknife working under a part the gripper is lifting.", "silicone, top + side")

# knee profile helper
x = np.linspace(0, 10, 300)
bone = 2.2 + 1.6 * np.exp(-((x - 3.0) / 1.8) ** 2) + 1.6 * np.exp(-((x - 7.0) / 1.8) ** 2)

# 4 coarse removal (wax_layers on the knee)
ax = axs[3]
ax.fill_between(x, 0, bone, color=BONE, ec=BONEE, lw=1.5); ax.text(4.3, 0.8, "printed knee (bone)", fontsize=10, color=BONEE)
top = np.full_like(x, 6.0)
ax.fill_between(x, bone, top, color=WAX, alpha=0.9); ax.plot(x, top, color=WAXE)
for z in (5.4, 4.8):
    ax.plot(x, np.maximum(np.full_like(x, z), bone), color=WAXE, ls="--", lw=1)
ax.plot(x, bone + 0.6, color="k", ls=":", lw=1.3); ax.text(8.9, 4.3, "stop height", fontsize=9)
for z in (5.7, 5.1):
    arrow(ax, (1.0, z), (8.8, z), KNIFE, lw=1.6, ms=12)
knife(ax, (1.0, 5.7), ang=25, L=2.0)
ax.text(0.2, 6.3, "wax", color=WAXE, fontsize=10)
ax.set_xlim(-0.3, 10.8); ax.set_ylim(-0.3, 7.6)
frame(ax, "4  Coarse removal (trimming)", "wax_layers on the knee (existing, moved). Tangential slicing,\nlayer by layer, down to a set height over the bone.\nChallenge: bone is a no-go zone; held blade angle.", "wax-on-knee, side view")

# 5 defect margin squaring (new)
ax = axs[4]
ax.fill_between(x, 0, bone, color=BONE, ec=BONEE, lw=1.5)
wax = bone + 0.9
xl, xr = 5.9, 8.1
ax.fill_between(x, bone, wax, where=(x < xl) | (x > xr), color=WAX, ec=WAXE)
bl, br = np.interp(xl, x, bone), np.interp(xr, x, bone)
ax.plot([xl, xl], [bl, np.interp(xl, x, wax)], color=KNIFE, lw=3); ax.plot([xr, xr], [br, np.interp(xr, x, wax)], color=KNIFE, lw=3)
ax.text(6.25, np.interp(7, x, bone) + 0.25, "defect\n(cleared)", fontsize=9, ha="left")
knife(ax, (xl, bl + 0.05), ang=90, L=2.4, lab=False); ax.text(xl - 0.5, bl + 2.7, "knife 90°", color=KNIFE, fontsize=10)
ax.annotate("full depth,\nstop AT bone", (xl, bl), (2.0, 5.6), fontsize=9, arrowprops=dict(arrowstyle="->"))
ax.add_patch(Ellipse((2.2, 7.0), 2.0, 1.1, fc="none", ec=KNIFE, lw=2, ls="--")); ax.text(3.4, 6.9, "top: trace the\noutline", fontsize=9, color=KNIFE)
ax.set_xlim(-0.3, 10.8); ax.set_ylim(-0.3, 8.2)
frame(ax, "5  Defect margin squaring  (NEW)", "Vertical margin squaring: trace a focal defect with the blade\nat 90°, full wax thickness, stop exactly at the printed bone.\nChallenge: full depth at hard tissue on a curved surface.", "wax-on-knee, side view")

# legend panel
ax = axs[5]; ax.axis("off")
ax.text(0.02, 0.92, "Two setups, five tasks", fontsize=14, fontweight="bold", transform=ax.transAxes)
rows = [(SIL, SILE, "silicone block: soft tissue (tasks 1-3)"), (WAX, WAXE, "wax layer: cartilage (tasks 4-5)"),
        (BONE, BONEE, "3D-printed knee: bone, a keep-out"), ("#f4a261", "#b5651d", "silicone tube: vessel")]
for i, (fc, ec, t) in enumerate(rows):
    ax.add_patch(Rectangle((0.03, 0.74 - i * 0.09), 0.07, 0.05, fc=fc, ec=ec, transform=ax.transAxes))
    ax.text(0.13, 0.765 - i * 0.09, t, fontsize=11, va="center", transform=ax.transAxes)
ax.plot([0.03, 0.10], [0.355, 0.355], color=KNIFE, lw=4, transform=ax.transAxes); ax.text(0.13, 0.355, "knife (right arm), cut path", fontsize=11, va="center", transform=ax.transAxes)
ax.plot([0.03, 0.10], [0.265, 0.265], color=GRIP, lw=4, transform=ax.transAxes); ax.text(0.13, 0.265, "gripper (left arm)", fontsize=11, va="center", transform=ax.transAxes)
ax.text(0.03, 0.12, "Every move certified by SCOTS (per-arm + relative\ncontroller, tools >= 4 mm apart); monitors are backup.\nSchematic, not to scale.", fontsize=10, transform=ax.transAxes)

fig.tight_layout(h_pad=4.5)
fig.subplots_adjust(bottom=0.08)
fig.savefig(__file__.replace("_fig.py", ".png"), dpi=130)
print("saved")

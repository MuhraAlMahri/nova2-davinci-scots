import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from nova2scots import config, routes
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
t = cfg.tasks.wax_layers
start = {a: np.asarray(t[f"start_{a}"], float) for a in ("right", "left")}
r, info = routes.wax_layers_routes(cfg, t, start)
kn = [w.p for w in r["right"][1]]; vc = [w.p for w in r["left"][1]]
(cx, cy), R = cfg.task.wax.center_xy, cfg.task.wax.radius
layers, strips = info["layers"], info["strips"]
BL = 26.0  # blade length drawn (tip at x, blade back toward -x)

# per piece j (first 2 pieces): current = knife 6 pts, nozzle 4 pts
A_k = [kn[0:6], kn[6:12]]
A_v = [vc[0:4], vc[4:8]]
A_klab = ["over the front", "down (slice start)", "slice end", "up & on", "around: far corner", "around: front corner"]
A_vlab = ["over the sweep start", "sweep start", "sweep end", "up (piece clean)"]
B_k = [[p[1], p[2], np.array([p[4][0], p[2][1], p[4][2]]), p[5]] for p in A_k]
B_v = [[p[1], p[2]] for p in A_v]
B_klab = ["slice start", "slice end", "around: far corner", "around: front corner"]
B_vlab = ["sweep start", "sweep end"]

KC, VC = "#c0392b", "#1f6fb2"

def draw(ax_top, ax_side, K, V, klab, vlab, title):
    # top view
    ax = ax_top
    ax.add_patch(Circle((cx, cy), R, fc="#f3e2a9", ec="#b8962e", lw=1.5, zorder=0))
    for a, b in strips:
        ax.axvline(a, color="#b8962e", lw=0.5, ls=":", zorder=0)
    ax.axvline(strips[-1][1], color="#b8962e", lw=0.5, ls=":", zorder=0)
    for k, (a, b) in enumerate(strips):
        ax.text(0.5 * (a + b), cy - R - 14, f"strip {k+1}", ha="center", fontsize=8, color="#7a6420")
    n = 1
    for j in range(2):
        alpha = 1.0 if j == 0 else 0.45
        k = np.array(K[j]); v = np.array(V[j])
        ax.plot(k[:, 0], k[:, 1], "-", color=KC, lw=1.4, alpha=alpha)
        ax.plot(v[:, 0], v[:, 1], "-", color=VC, lw=1.4, alpha=alpha)
        # blade at the slice start
        ax.plot([k[klab.index("slice start" if "slice start" in klab else "down (slice start)"), 0] - BL, k[klab.index("slice start" if "slice start" in klab else "down (slice start)"), 0]],
                [k[klab.index("slice start" if "slice start" in klab else "down (slice start)"), 1]] * 2, color=KC, lw=4, alpha=0.25 * alpha, solid_capstyle="butt")
        for i, p in enumerate(k):
            ax.scatter(*p[:2], s=60, color=KC, ec="w", zorder=5, alpha=alpha)
            same = [m + 1 for m, q in enumerate(k) if np.allclose(q[:2], p[:2])]
            if j == 0 and same[0] == i + 1: ax.annotate("K" + ",".join(map(str, same)), p[:2], xytext=(7, 4), textcoords="offset points", fontsize=10, color=KC, weight="bold", zorder=7)
        for i, p in enumerate(v):
            ax.scatter(*p[:2], s=60, color=VC, ec="w", zorder=5, alpha=alpha, marker="s")
            same = [m + 1 for m, q in enumerate(v) if np.allclose(q[:2], p[:2])]
            if j == 0 and same[0] == i + 1: ax.annotate("N" + ",".join(map(str, same)), p[:2], xytext=(-34, 2), textcoords="offset points", fontsize=10, color=VC, weight="bold", zorder=7)
    ax.set_aspect("equal"); ax.set_xlim(275, 385); ax.set_ylim(80, 205)
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)  — the cut goes toward +y")
    ax.set_title("Top view: piece 1 labelled, piece 2 (next strip) faded", fontsize=10)
    # side view of piece 1: y (along the cut) vs z
    ax = ax_side
    for i, (z0, z1) in enumerate(layers):
        ax.add_patch(Rectangle((cy - R, z0), 2 * R, z1 - z0, fc="#f3e2a9" if i else "#e8c95a", ec="#b8962e", lw=0.8))
        ax.text(cy + R + 2, 0.5 * (z0 + z1), f"layer {i+1}", fontsize=7, va="center", color="#7a6420")
    ax.add_patch(Rectangle((cy - R, 90), 2 * R, 10, fc="#ddd", ec="#999"))
    ax.text(cy, 95, "rest of the wax / stand", ha="center", va="center", fontsize=7, color="#666")
    k = np.array(K[0]); v = np.array(V[0])
    ax.plot(k[:, 1], k[:, 2], "-", color=KC, lw=1.4); ax.plot(v[:, 1], v[:, 2], "-", color=VC, lw=1.4)
    rows = []
    for i, p in enumerate(k):
        ax.scatter(p[1], p[2], s=70, color=KC, ec="w", zorder=5)
        ax.annotate(f"K{i+1}", (p[1], p[2]), xytext=(6, 6), textcoords="offset points", fontsize=10, color=KC, weight="bold")
        rows.append((f"K{i+1}", klab[i], p, KC))
    for i, p in enumerate(v):
        ax.scatter(p[1], p[2], s=70, color=VC, ec="w", zorder=5, marker="s")
        ax.annotate(f"N{i+1}", (p[1], p[2]), xytext=(-6, 8), textcoords="offset points", fontsize=10, color=VC, weight="bold")
        rows.append((f"N{i+1}", vlab[i], p, VC))
    ax.set_xlim(85, 200); ax.set_ylim(88, 130)
    ax.set_xlabel("y (mm), along the cut"); ax.set_ylabel("z (mm)")
    ax.set_title("Side view, piece 1 (top layer, strip 1)", fontsize=10)
    txt = "\n".join(f"{n:6s} {lab:22s} ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f})" for n, lab, p, c in rows)
    ax_side.figure.text(0.555, 0.06, txt, family="monospace", fontsize=9, va="bottom")
    ax_top.figure.suptitle(title, fontsize=12, weight="bold", x=0.02, ha="left")

for name, K, V, kl, vl, title in [
    ("A_current", A_k, A_v, A_klab, A_vlab,
     f"Option A (current, works in sim): knife {len(A_klab)} points per piece, nozzle {len(A_vlab)}  — 12 pieces = {12*6} + {12*4} points"),
    ("B_minimal", B_k, B_v, B_klab, B_vlab,
     f"Option B (slice/sweep start + end only, knife keeps the way back around): knife 4 per piece, nozzle 2"),
]:
    fig = plt.figure(figsize=(14, 7.2))
    at = fig.add_axes([0.05, 0.1, 0.42, 0.8]); asd = fig.add_axes([0.55, 0.42, 0.42, 0.48])
    draw(at, asd, K, V, kl, vl, title)
    fig.text(0.05, 0.02, "red circles K = knife tip (right arm)    blue squares N = suction nozzle (left arm)    "
             "line = order of the target points (SCOTS plans the real path between them)", fontsize=8)
    fig.savefig(f"scratch_rcm/wax_options/{name}.png", dpi=130)
print("ok")

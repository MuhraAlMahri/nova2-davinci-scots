#!/usr/bin/env python3
"""Figures of the final report, made from the real-arm tick logs in results/hardware (read only).
    .venv/bin/python docs/final_report/make_figures.py"""
import os, shutil, subprocess
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
H, OUT = os.path.join(ROOT, "results", "hardware"), os.path.join(os.path.dirname(os.path.abspath(__file__)), "fig")
KN, GR, INK, SUB, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 8, "axes.edgecolor": "#bbbbbb", "axes.linewidth": 0.7,
                     "xtick.color": SUB, "ytick.color": SUB, "axes.labelcolor": SUB, "text.color": INK})


def support_masks(z):
    """Ticks where the knife moves inside the sponge, and where the gripper tip is on the sponge (model sponge box)."""
    K, G = z["right_p"], z["left_p"]
    ins = (K[:, 0] > 305) & (K[:, 0] < 407) & (K[:, 1] >= 44) & (K[:, 1] <= 116) & (K[:, 2] <= 30.5)
    mv = np.r_[np.linalg.norm(np.diff(K, axis=0), axis=1) > 0.05, False]
    on = (G[:, 0] > 306) & (G[:, 0] < 407) & (G[:, 1] >= 45) & (G[:, 1] <= 115) & (G[:, 2] <= 30.5)
    return ins & mv, on


def support_figure():
    runs = [("(a) first real run:", "t11_demo1_20261201-110246", (14, 56)),
            ("(b) after the fixes:", "t11_demo1_20261201-120915", (14, 50))]
    fig, axs = plt.subplots(2, 2, figsize=(7.2, 3.4), sharex="col")
    for c, (title, d, (t0, t1)) in enumerate(runs):
        z = np.load(os.path.join(H, d, "ticks.npz"), allow_pickle=True); t = z["t"]; K, G = z["right_p"], z["left_p"]
        cut, on = support_masks(z); bad = cut & ~on; sel = (t > t0) & (t < t1)
        for r, (y, col, lab) in enumerate(((K[:, 1], KN, "knife tip y (mm)"), (G[:, 2], GR, "gripper tip height (mm)"))):
            ax = axs[r, c]; ax.plot(t[sel], y[sel], color=col, lw=1.2)
            dd = np.diff(np.r_[0, (bad & sel).astype(int), 0]); a, b = np.where(dd == 1)[0], np.where(dd == -1)[0] - 1
            for i, j in zip(a, b):
                ax.axvspan(t[i], t[min(j + 1, len(t) - 1)], color="#d03b3b", alpha=0.18, lw=0)
            ax.grid(axis="y", color=GRID, lw=0.6); ax.set_axisbelow(True)
            for s_ in ("top", "right"): ax.spines[s_].set_visible(False)
            if c == 0: ax.set_ylabel(lab)
            if r == 1:
                ax.axhline(30, color=SUB, lw=0.7, ls=(0, (4, 3))); ax.set_ylim(15, 90); ax.set_xlabel("time in the task (s)")
                if c == 0: ax.text(t[sel][0] + 0.3, 20.5, "dashed: sponge top", fontsize=7, color=SUB)
            else:
                ax.set_title(f"{title} {int(bad.sum())} of {int(cut.sum())} unsupported", loc="left", fontsize=8, fontweight="bold")
                ax.set_ylim(40, 135)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "support.png"), dpi=220, facecolor="white"); plt.close(fig)


def holds_figure():
    fig, ax = plt.subplots(figsize=(3.4, 2.7))
    ax.add_patch(Rectangle((306.3, 45), 100, 70, fc="#f3efe2", ec="#8a8470", lw=1.0))
    ax.text(309, 64, "sponge (top view)", fontsize=6.8, color=SUB)
    ax.annotate("", xy=(386.8, 46), xytext=(386.8, 131), arrowprops=dict(arrowstyle="-|>", color=KN, lw=1.8))
    ax.text(389.5, 127, "cut line x = 386.8", fontsize=7, color=KN)
    for (x, y), n in (((356, 80), "1"), ((310, 53), "2"), ((385, 111), "3")):
        ax.plot([x], [y], "o", ms=11, color=GR, mec="white", mew=1.2)
        ax.text(x, y, n, ha="center", va="center", fontsize=7.5, color="white", fontweight="bold")
    ax.text(356, 70.5, "hold 1: knife y 127 to 113", ha="center", fontsize=6.6, color=INK)
    ax.text(318, 51, "hold 2: y 111 to 70", fontsize=6.6, color=INK)
    ax.text(377, 102, "hold 3: y 67 to 46,\nback to 68", fontsize=6.6, color=INK, ha="right")
    P = np.array([[310, 53, ], [330, 38], [410, 38], [432, 70], [430, 112], [405, 120], [386, 113]])
    ax.plot(P[:, 0], P[:, 1], color=GR, lw=0.9, ls=(0, (3, 2)))
    ax.annotate("", xy=(386.5, 112.5), xytext=(405, 120), arrowprops=dict(arrowstyle="-|>", color=GR, lw=0.9))
    ax.text(436, 80, "route searched\naround the\nstanding knife", fontsize=6.4, color=GR)
    ax.set_xlim(296, 478); ax.set_ylim(30, 136); ax.set_aspect("equal"); ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
    for s_ in ("top", "right"): ax.spines[s_].set_visible(False)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "holds.png"), dpi=220, facecolor="white"); plt.close(fig)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    support_figure(); holds_figure()
    shutil.copy(os.path.join(H, "tracking_report_20261201-143253.png"), os.path.join(OUT, "tracking.png"))
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-ss", "20", "-i", os.path.join(H, "t11_demo1_20261201-143253", "video.mp4"),
                    "-frames:v", "1", os.path.join(OUT, "frame_t11.jpg")], check=False)
    print(sorted(os.listdir(OUT)))

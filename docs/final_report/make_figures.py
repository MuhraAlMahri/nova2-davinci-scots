#!/usr/bin/env python3
"""Figures of the final report, made from the real-arm run logs in results/hardware and the T12 plan (read only).

    .venv/bin/python docs/final_report/make_figures.py

Writes into docs/final_report/latex/fig: frame_t12.jpg (replay frame of the real T12 run), t12_plan.png (T12's cut leg
from above), t12_support.png (the real T12 run: knife in the sponge against gripper on the sponge), tracking.png and
tracking_jitter.png (scripts/tracking_report.py and scripts/plot_tracking_jitter.py on the four runs of the report).
Not made here: pipeline.png (a drawing) and tasks_sim.jpg (four replay frames of simulator runs of the tasks,
scripts/run_sim.py --task <task> --robot sim)."""
import os, shutil, subprocess, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "..")
H, OUT = os.path.join(ROOT, "results", "hardware"), os.path.join(HERE, "latex", "fig")
RUNS = {"T1": "swap_demo4_20261212-223413", "T2": "probe_demo1_20261212-223642",       # the runs of the report's table
        "T5": "t5_demo1_20261212-223914", "T12": "t12_demo1_20261212-224107"}          # (scripts/run_table.py)
X0, X1, Y0, Y1, TOP = 307.8, 356.8, 104.1, 139.1, 82.0                                 # the sponge model in those runs (mm)
KN, GR, INK, SUB, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 7, "axes.edgecolor": "#bbbbbb", "axes.linewidth": 0.7,
                     "xtick.color": SUB, "ytick.color": SUB, "axes.labelcolor": SUB, "text.color": INK})


def spans(mask):
    d = np.diff(np.r_[0, mask.astype(int), 0])
    return list(zip(np.where(d == 1)[0], np.where(d == -1)[0] - 1))


def support_masks(z):
    """Ticks where the knife tip is in the sponge, where it also moves, and where the gripper tip is on the sponge
    (the sponge model box; the same test as scripts/run_table.py)."""
    K, G = z["right_p"], z["left_p"]
    ins = (K[:, 0] > X0 - 1) & (K[:, 0] < X1 + 1) & (K[:, 1] >= Y0 - 1) & (K[:, 1] <= Y1 + 1) & (K[:, 2] <= TOP + 0.5)
    mv = np.r_[np.linalg.norm(np.diff(K, axis=0), axis=1) > 0.05, False]
    on = (G[:, 0] > X0) & (G[:, 0] < X1 + 1) & (G[:, 1] >= Y0) & (G[:, 1] <= Y1) & (G[:, 2] <= TOP + 0.5)
    return ins, ins & mv, on


def shaft(ax, tip, d, col, w=8.0, length=80.0):
    """A shaft seen from above: a strip of the shaft's width from the tip along d (xy part of the tip-to-housing vector)."""
    d2 = np.asarray(d[:2], float); n = d2 / np.linalg.norm(d2); o = np.array([-n[1], n[0]]) * w / 2
    a, b = np.asarray(tip, float), np.asarray(tip, float) + n * length
    ax.add_patch(Polygon([a + o, b + o, b - o, a - o], closed=True, fc=col, ec="none", alpha=0.16, zorder=1))


def plan_figure():
    """T12's cut leg from above: the plan that ran (results/plan_preview/t12_work.npz) on the sponge."""
    z = np.load(os.path.join(ROOT, "results", "plan_preview", "t12_work.npz"))
    K, G = z["knife"], z["gripper"]
    fig, ax = plt.subplots(figsize=(3.5, 2.86))
    ax.add_patch(Rectangle((X0, Y0), X1 - X0, Y1 - Y0, fc="#f3efe2", ec="#8a8470", lw=0.9, zorder=0))
    ax.text(334.0, 113.0, "sponge (top view)", fontsize=6.2, color="#6b6656", va="center", ha="center")
    # the tools while the knife cuts: knife tip in the cut, gripper tip on its press point (shaft directions of the arm model)
    shaft(ax, (352.0, 129.0), (-204.1, -69.8), KN); shaft(ax, (310.0, 108.0), (213.1, -49.3), GR)
    ax.text(288.5, 107.2, "knife shaft", fontsize=6.0, color=KN, rotation=18.9, ha="center", va="center")
    ax.text(362.0, 96.0, "gripper shaft", fontsize=6.0, color=GR, rotation=-13.0, ha="center", va="center")
    ax.plot(K[:, 0], K[:, 1], color=KN, lw=0.8, alpha=0.45, zorder=2)
    ax.plot(G[:, 0], G[:, 1], color=GR, lw=0.8, alpha=0.55, zorder=2)
    ax.annotate("", xy=(352.0, 123.1), xytext=(352.0, 165.0), zorder=4,
                arrowprops=dict(arrowstyle="-|>", color=KN, lw=1.8, shrinkA=0, shrinkB=0))
    ax.text(355.5, 157.5, "push cut at x = 352,\nfrom 26 mm behind\nthe sponge", fontsize=6.4, color=KN, va="center", linespacing=1.25)
    ax.plot([360.0, 360.0], [123.1, 139.1], color=INK, lw=0.7)
    for y in (123.1, 139.1):
        ax.plot([358.8, 361.2], [y, y], color=INK, lw=0.7)
    ax.text(362.5, 131.1, "16 mm cut\n(of 35 mm)", fontsize=6.4, color=INK, va="center", linespacing=1.25)
    for (x, y), n in (((310.0, 108.0), "1"), ((352.0, 132.0), "2")):
        ax.plot([x], [y], "o", ms=9.5, color=GR, mec="white", mew=1.0, zorder=6)
        ax.text(x, y - 0.15, n, ha="center", va="center", fontsize=6.6, color="white", fontweight="bold", zorder=7)
    ax.text(277.0, 96.0, "1: the gripper presses the corner", fontsize=6.4, color=GR, ha="left", va="center")
    ax.annotate("2: jaws open\nacross the cut", xy=(350.4, 133.8), xytext=(345.5, 146.0), fontsize=6.4, color=GR, va="center",
                ha="right", linespacing=1.25, arrowprops=dict(arrowstyle="-", color=GR, lw=0.6, shrinkA=1, shrinkB=4))
    for P, col in ((K, KN), (G, GR)):
        ax.plot([P[0, 0]], [P[0, 1]], "o", ms=5, mfc="white", mec=col, mew=1.2, zorder=5)
    ax.text(K[0, 0] - 3.0, K[0, 1] + 0.2, "knife tip after\nthe crossing", fontsize=6.2, color=KN, ha="right", va="center", linespacing=1.2)
    ax.text(G[0, 0] - 3.0, G[0, 1] + 3.0, "gripper tip after\nthe crossing", fontsize=6.2, color=GR, ha="center", va="bottom", linespacing=1.2)
    ax.set_xlim(268, 394); ax.set_ylim(91, 191); ax.set_aspect("equal")
    ax.set_xlabel("x (mm):  knife arm's side  →  gripper arm's side"); ax.set_ylabel("y (mm):  front  →  back")
    for s_ in ("top", "right"): ax.spines[s_].set_visible(False)
    fig.tight_layout(pad=0.4); fig.savefig(os.path.join(OUT, "t12_plan.png"), dpi=300, facecolor="white"); plt.close(fig)


def support_figure():
    """The real T12 run: when the knife tip is in the sponge and when the gripper tip is on it (logged tip positions)."""
    z = np.load(os.path.join(H, RUNS["T12"], "ticks.npz"), allow_pickle=True); t = z["t"]; K, G = z["right_p"], z["left_p"]
    ins, cut, on = support_masks(z); bad = cut & ~on
    off = (z["right_mode"] != "NOMINAL") | (z["left_mode"] != "NOMINAL")
    holds = [(t[i], t[j]) for i, j in spans(off) if t[j] - t[i] > 0.2]
    sel = (t >= 6) & (t <= 48); i0, j0 = np.where(ins)[0][[0, -1]]; on_s = spans(on)
    fig, axs = plt.subplots(2, 1, figsize=(3.5, 2.75), sharex=True)
    for ax, (y, col, lab) in zip(axs, ((K[:, 1], KN, "knife tip y (mm)"), (G[:, 2], GR, "gripper tip height (mm)"))):
        for i, j in on_s:
            ax.axvspan(t[i], t[j], color=GR, alpha=0.13, lw=0)
        ax.axvspan(t[i0], t[j0], color=KN, alpha=0.22, lw=0)
        for a, b in holds:
            ax.axvspan(a, b, color="#000000", alpha=0.10, lw=0)
        ax.plot(t[sel], y[sel], color=col, lw=1.1)
        ax.grid(axis="y", color=GRID, lw=0.6); ax.set_axisbelow(True); ax.set_ylabel(lab)
        for s_ in ("top", "right"): ax.spines[s_].set_visible(False)
    a0, a1 = axs
    a0.axhline(Y1, color=SUB, lw=0.6, ls=(0, (4, 3))); a0.set_ylim(112, 205); a0.set_yticks([120, 140, 160, 180])
    a0.text(47.8, Y1 + 1.5, "back edge of the sponge", fontsize=5.8, color=SUB, ha="right", va="bottom")
    a1.axhline(TOP, color=SUB, lw=0.6, ls=(0, (4, 3))); a1.set_ylim(66, 176); a1.set_yticks([80, 110, 140, 170])
    a1.text(47.8, TOP + 2.5, "sponge top", fontsize=5.8, color=SUB, ha="right", va="bottom")
    p0, k0, k1 = t[on_s[0][0]], t[i0], t[j0]; e0, e1 = t[on_s[-1][0]], t[on_s[-1][1]]
    a0.text((p0 + k1) / 2 - 1.0, 197.5, "gripper presses the corner", fontsize=6.0, color="#b4551f", ha="center", va="center")
    a0.annotate("knife in\nthe sponge", xy=(k1 - 0.1, 126), xytext=(k1 + 1.8, 126), fontsize=6.0, color=KN, va="center",
                linespacing=1.15, arrowprops=dict(arrowstyle="-", color=KN, lw=0.6))
    a0.text((e0 + e1) / 2, 197.5, "jaws open the cut", fontsize=6.0, color="#b4551f", ha="center", va="center")
    if holds:
        a0.text(holds[0][1] + 0.5, 120.5, "0.5 s safety hold", fontsize=5.8, color=SUB, va="center")
    a1.set_xlabel("time in the task (s)"); a1.set_xlim(6, 48)
    fig.tight_layout(pad=0.4, h_pad=0.5); fig.savefig(os.path.join(OUT, "t12_support.png"), dpi=300, facecolor="white"); plt.close(fig)
    print("T12 run: %d cutting ticks, %d unsupported; the gripper presses %.2f to %.2f s, the knife is in the sponge %.2f to "
          "%.2f s, the jaws press on the cut %.2f to %.2f s; holds %s" % (cut.sum(), bad.sum(), p0, t[on_s[0][1]], k0, k1, e0, e1, holds))


def scene_frame(at_s=26):
    """One frame of the replay of the real T12 run in the scene model (the run's video.mp4), with the knife in the cut."""
    exe = shutil.which("ffmpeg")
    if exe is None:
        import imageio_ffmpeg
        exe = imageio_ffmpeg.get_ffmpeg_exe()
    subprocess.run([exe, "-loglevel", "error", "-y", "-ss", str(at_s), "-i", os.path.join(H, RUNS["T12"], "video.mp4"),
                    "-frames:v", "1", "-q:v", "2", os.path.join(OUT, "frame_t12.jpg")], check=True)


def tracking_figures():
    """Commanded against measured tip speed and the tracking error, and the error's jitter, for the four runs."""
    dirs = [os.path.join(H, r) for r in RUNS.values()]
    subprocess.run([sys.executable, os.path.join(ROOT, "scripts", "tracking_report.py"), "--out", os.path.join(OUT, "tracking.png"),
                    *dirs], check=True)
    subprocess.run([sys.executable, os.path.join(ROOT, "scripts", "plot_tracking_jitter.py"), "--out",
                    os.path.join(OUT, "tracking_jitter.png"), *RUNS.values()], check=True)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    plan_figure(); support_figure(); scene_frame(); tracking_figures()
    print(sorted(os.listdir(OUT)))

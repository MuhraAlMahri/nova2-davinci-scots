#!/usr/bin/env python3
"""Tracking report of real-arm runs: commanded vs measured tip speed (the jitter) and the tracking error of both tips.

Takes the LATEST run of each named task in results/hardware (or explicit run folders), prints the numbers and saves one
figure. Read-only on the runs; safe to use while nothing is moving.
    .venv/bin/python scripts/tracking_report.py                    # swap probe t5 t12
    .venv/bin/python scripts/tracking_report.py t5 t12
    .venv/bin/python scripts/tracking_report.py results/hardware/<run folder>
    .venv/bin/python scripts/tracking_report.py --out fig.png swap probe t5 t12     # save the figure there
    .venv/bin/python scripts/tracking_report.py --cap 40 t12                         # tip-speed cap of the runs (mm/s)

The logged command u is the safety filter's output; the robot I/O then scales the tip speed (3D) down to the run's cap
(safety.demo.speed_cap, 40 mm/s in the real runs), so a requested 30 mm/s per axis can reach 52 mm/s before the cap. The
command is plotted and compared after that cap: what the arm was sent.
"""
import glob, os, sys, time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
H = os.path.join(ROOT, "results", "hardware")
NAME = {"swap": "T1 swap ×4", "probe": "T2 probe", "t5": "T5", "t12": "T12"}      # any other run is labelled by its task name
ARM = {"right": ("knife", "#257de0"), "left": ("gripper", "#f47230")}
INK, SUB, GRID, CMD = "#191919", "#666666", "#e6e6e6", "#444444"
CAP = 40.0                                                         # mm/s, safety.demo.speed_cap of the real runs


def pick(args):
    runs = []
    for a in args or ["swap", "probe", "t5", "t12"]:
        if os.path.isdir(a):
            d = os.path.normpath(a)
        else:
            c = sorted(glob.glob(os.path.join(H, f"{a}_demo*_*")), key=lambda s: s.rsplit("_", 1)[1])
            c = [x for x in c if os.path.exists(os.path.join(x, "ticks.npz"))]
            if not c:
                print(f"no run of '{a}' in results/hardware, skipped"); continue
            d = c[-1]
        task = os.path.basename(d).split("_demo")[0]
        runs.append((NAME.get(task, task), d))
    return runs


def shade(ax, t, off):
    """Grey bands where the safety supervisor is not in normal tracking (hold, retract, recovery, degraded)."""
    d = np.diff(np.r_[0, off.astype(int), 0]); a, b = np.where(d == 1)[0], np.where(d == -1)[0] - 1
    for i, j in zip(a, b):
        ax.axvspan(t[i], t[min(j + 1, len(t) - 1)], color="#000000", alpha=0.08, lw=0)


def main():
    global CAP
    args, out = sys.argv[1:], None
    if "--cap" in args:                                            # tip-speed cap applied in the robot I/O (mm/s)
        i = args.index("--cap"); CAP = float(args[i + 1]); del args[i:i + 2]
    if "--out" in args:                                            # where to save the figure (default: results/hardware)
        i = args.index("--out"); out = args[i + 1]; del args[i:i + 2]
    runs = pick(args)
    if not runs:
        sys.exit("nothing to report")
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "axes.edgecolor": "#bbbbbb", "axes.linewidth": 0.8,
                         "xtick.color": SUB, "ytick.color": SUB, "axes.labelcolor": SUB, "text.color": INK})
    fig, axs = plt.subplots(len(runs), 3, figsize=(15.5, 2.75 * len(runs) + 0.9), squeeze=False,
                            gridspec_kw={"width_ratios": [1.25, 1.25, 1.0]})
    rows = []
    for r, (title, d) in enumerate(runs):
        z = np.load(os.path.join(d, "ticks.npz"), allow_pickle=True); t = z["t"]; dt = float(np.median(np.diff(t)))
        for c, a in enumerate(("right", "left")):
            nm, col = ARM[a]; p, e = z[f"{a}_p"], z[f"{a}_err"]
            hold = np.isnan(z[f"{a}_u"]).any(axis=1)               # no command logged: the safety supervisor holds
            u = np.nan_to_num(z[f"{a}_u"])
            un = np.linalg.norm(u, axis=1, keepdims=True); u = u * np.minimum(1.0, CAP / np.maximum(un, 1e-9))  # as sent
            nom = z[f"{a}_mode"] == "NOMINAL"
            w = 2                                                  # measured velocity over +-40 ms: shows the jitter
            v = (p[2 * w:] - p[:-2 * w]) / (2 * w * dt); tv = t[w:-w]
            W = int(round(0.1 / dt)); vs = (p[2 * W:] - p[:-2 * W]) / (2 * W * dt); uc = u[W:-W]
            lag = min((float(np.sqrt(np.mean(np.sum((vs[l:] - uc[:len(vs) - l]) ** 2, axis=1)))), l)
                      for l in range(0, int(0.5 / dt)))[1]         # the arm's response delay
            n = len(vs) - lag; dv = vs[lag:] - uc[:n]
            spc, spa = np.linalg.norm(uc[:n], axis=1), np.linalg.norm(vs[lag:], axis=1)
            okc = np.convolve(~hold & nom, np.ones(2 * W + 1), "valid")[:n] > 2 * W      # whole window in normal tracking
            dv = dv[okc] if okc.any() else dv; mov = (spc > 5) & okc
            fast = np.linalg.norm(v, axis=1)[W - w:][lag:][:n]
            jit = float(np.std(fast[mov] - spa[mov])) if mov.any() else 0.0        # wiggle around the 0.2 s mean
            jmax = float(np.abs(fast[mov] - spa[mov]).max()) if mov.any() else 0.0
            ax = axs[r, c]
            ax.step(t, np.linalg.norm(u, axis=1), where="post", color=CMD, lw=1.3, label="commanded (capped)")
            shade(ax, t, ~nom)
            ax.plot(tv, np.linalg.norm(v, axis=1), color=col, lw=0.9, alpha=0.95, label="measured")
            ax.set_ylim(0, 66); ax.set_yticks([0, 10, 20, 30, 40]); ax.set_xlim(0, t[-1])
            ax.grid(axis="y", color=GRID, lw=0.7); ax.set_axisbelow(True)
            ax.set_title(f"{title}: {nm} tip speed (mm/s)", loc="left", fontsize=10, fontweight="bold", color=INK)
            ax.text(0.995, 0.985, f"jitter ±{jit:.1f} mm/s typical, {jmax:.1f} worst   delay {lag * dt:.2f} s\n"
                    f"mismatch per axis: typical {np.sqrt(np.mean(dv ** 2)):.1f}, worst {np.abs(dv).max():.1f} mm/s",
                    transform=ax.transAxes, ha="right", va="top", fontsize=8, color=SUB)
            for s_ in ("top", "right"): ax.spines[s_].set_visible(False)
            ax.legend(loc="upper left", frameon=False, fontsize=8, borderaxespad=0.2, handlelength=1.6)
            en = np.where(nom, e, -1.0); i = int(en.argmax())      # tracking error while in normal tracking
            rows.append((title, nm, float(en.max()), float(t[i]), float(e[nom].mean()), float(np.percentile(e[nom], 95)),
                         float(e.max()), 100.0 * float(np.mean(~nom)), jit, jmax,
                         float(np.sqrt(np.mean(dv ** 2))), float(np.abs(dv).max()),
                         float(np.mean(np.abs(dv).max(axis=1) > 8.0)) * 100, lag * dt))
        ax = axs[r, 2]; top = max(19.0, max(float(z[f"{a}_err"].max()) for a in ARM) * 1.35)
        shade(ax, t, (z["right_mode"] != "NOMINAL") | (z["left_mode"] != "NOMINAL"))
        for a in ("right", "left"):
            nm, col = ARM[a]; e = z[f"{a}_err"]; i = int(np.where(z[f"{a}_mode"] == "NOMINAL", e, -1.0).argmax())
            ax.plot(t, e, color=col, lw=1.4, label=f"{nm} (worst {e[i]:.1f} mm at {t[i]:.0f} s)")
            ax.plot([t[i]], [e[i]], "o", ms=5, color=col, mec="white", mew=1.2)
        ax.axhline(12, color=SUB, lw=0.9, ls=(0, (4, 3)))
        ax.text(t[-1], 12.3, "12 mm: the plan slows down", ha="right", va="bottom", fontsize=8, color=SUB)
        ax.set_ylim(0, top); ax.set_yticks([0, 4, 8, 12]); ax.set_xlim(0, t[-1]); ax.grid(axis="y", color=GRID, lw=0.7); ax.set_axisbelow(True)
        ax.set_title(f"{title}: tracking error (mm)", loc="left", fontsize=10, fontweight="bold", color=INK)
        ax.legend(loc="upper left", frameon=False, fontsize=8, ncol=1, borderaxespad=0.2)
        for s_ in ("top", "right"): ax.spines[s_].set_visible(False)
    for ax in axs[-1]: ax.set_xlabel("time in the task (s)")
    stamp = max(os.path.basename(d).rsplit("_", 1)[1] for _, d in runs)
    fig.suptitle("Real arms: commanded vs measured tip speed, and tracking error", x=0.008, ha="left",
                 fontsize=13, fontweight="bold")
    fig.text(0.008, 1 - 0.42 / fig.get_figheight(), "Measured speed = tip position differenced over ±40 ms, so its wiggle is the jitter. "
             f"Commanded = what the arm was sent: 30 mm/s per axis, tip speed capped at {CAP:g} mm/s.\n"
             "Tracking error = distance of the tip from its planned point; the dot marks the worst moment in normal tracking. "
             "Grey = a safety hold or retract (not counted).", fontsize=9, color=SUB, va="top", linespacing=1.4)
    fig.tight_layout(rect=(0, 0, 1, 1 - 0.85 / fig.get_figheight()))
    out = out or os.path.join(H, f"tracking_report_{stamp}.png"); fig.savefig(out, dpi=130, facecolor="white")
    print("runs:"); [print("  ", os.path.relpath(d, ROOT)) for _, d in runs]
    print("(tracking error and mismatch are counted in normal tracking only; 'incl. holds' also counts safety holds and retracts)")
    print("%-12s %-8s | tracking error mm: worst (at s)  mean  95%%  incl. holds  %%time held | jitter mm/s: typ worst | mismatch mm/s: typ worst  %%>8 | delay s" % ("task", "arm"))
    for x in rows:
        print("%-12s %-8s |               %5.1f (%5.1f) %5.1f %5.1f       %5.1f       %5.1f |            %4.1f %5.1f |              %4.1f %5.1f %5.1f | %.2f" % x)
    print("saved", os.path.relpath(out, ROOT))


if __name__ == "__main__":
    main()

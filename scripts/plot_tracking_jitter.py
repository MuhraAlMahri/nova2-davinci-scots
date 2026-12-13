#!/usr/bin/env python3
"""Tracking error of both tips in real runs, and how jittery it is (reads results/hardware/<run>/ticks.npz; moves nothing).

    .venv/bin/python scripts/plot_tracking_jitter.py                      # the latest real run of every task run today
    .venv/bin/python scripts/plot_tracking_jitter.py t5_demo1_... t12_demo1_...
    .venv/bin/python scripts/plot_tracking_jitter.py --out fig.png t5_demo1_... t12_demo1_...

Left: tracking error |measured tip - reference tip| over time. Right: its jitter = the error minus its own 0.5 s moving
average (the slow lag removed), with the RMS and the largest tick-to-tick change (20 ms ticks) in the legend.
Output: results/analysis/tracking_jitter.png
"""
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
HW = ROOT / "results" / "hardware"
COL = {"right": "#1f6fb5", "left": "#d4622a"}
NAME = {"right": "knife", "left": "gripper"}
TASK = {"swap": "T1 swap ×4", "probe": "T2 probe", "t5": "T5", "t12": "T12"}
SAFETY, MAX_ERR, WIN = 20.0, 9.0, 0.5


def latest_per_task():
    runs = {}
    for d in sorted(HW.glob("*_demo*_*")):
        if (d / "ticks.npz").exists():
            day = d.name.rsplit("_", 1)[1].split("-")[0]
            runs[(d.name.split("_demo")[0], day)] = d
    last_day = max(k[1] for k in runs)
    return [d for (t, day), d in sorted(runs.items(), key=lambda kv: kv[1].name.rsplit("_", 1)[1]) if day == last_day]


def main():
    args, out = sys.argv[1:], None
    if "--out" in args:                                            # where to save the figure (default: results/analysis)
        i = args.index("--out"); out = Path(args[i + 1]); del args[i:i + 2]
    dirs = [HW / a for a in args] or latest_per_task()
    fig, axes = plt.subplots(len(dirs), 2, figsize=(13, 2.9 * len(dirs) + 0.9), squeeze=False)
    for row, d in zip(axes, dirs):
        z = np.load(d / "ticks.npz")
        t = z["t"]
        dt = float(np.median(np.diff(t)))
        n = max(3, int(round(WIN / dt)) | 1)
        for a in ("right", "left"):
            e = np.linalg.norm(z[a + "_p"] - z[a + "_ref"], axis=1)
            pad = np.pad(e, n // 2, mode="edge")
            jit = e - np.convolve(pad, np.ones(n) / n, mode="valid")
            step = np.abs(np.diff(e))
            row[0].plot(t, e, color=COL[a], lw=1.2, label=f"{NAME[a]}: max {e.max():.1f} mm, mean {e.mean():.1f} mm")
            row[1].plot(t, jit, color=COL[a], lw=0.9,
                        label=f"{NAME[a]}: RMS {np.sqrt(np.mean(jit ** 2)):.2f} mm, peak {np.abs(jit).max():.1f} mm, "
                              f"largest 20 ms change {step.max():.2f} mm")
        row[0].axhline(MAX_ERR, color="#555555", ls="--", lw=0.9)
        row[0].text(t[-1], MAX_ERR + 0.25, f"{MAX_ERR:g} mm", ha="right", va="bottom", fontsize=8, color="#555555")
        row[0].set_ylim(0, 12)
        row[0].set_ylabel("tracking error (mm)")
        task = d.name.split("_demo")[0]
        row[0].set_title(f"{TASK.get(task, task)}: tracking error", loc="left", fontsize=10)
        row[1].axhline(0, color="#999999", lw=0.6)
        row[1].set_ylim(-3, 3)
        row[1].set_ylabel("jitter (mm)")
        row[1].set_title(f"jitter: error minus its {WIN:g} s moving average", loc="left", fontsize=10)
        for ax in row:
            ax.grid(color="#e3e3e3", lw=0.6)
            ax.legend(fontsize=8, frameon=False, loc="upper left")
            ax.spines[["top", "right"]].set_visible(False)
    for ax in axes[-1]:
        ax.set_xlabel("time in the run (s)")
    fig.suptitle(f"Real runs: tip tracking error and its jitter (tool-to-tool safety distance {SAFETY:g} mm; "
                 f"|measured tip - reference tip|, {1000 * dt:.0f} ms ticks)", x=0.01, ha="left", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    out = out or ROOT / "results" / "analysis" / "tracking_jitter.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=130)
    print(out)


if __name__ == "__main__":
    main()

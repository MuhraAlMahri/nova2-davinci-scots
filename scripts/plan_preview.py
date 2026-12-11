"""
Draw a task's PLAN for approval before anything is simulated or run: the planned tip paths of both arms (top view,
front view, height over time) with the sponge, from the same planner the simulator uses. Nothing is simulated or sent.

    .venv/bin/python scripts/plan_preview.py --task t12        # -> results/plan_preview/t12.png
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import nova2scots  # noqa: E402,F401
from nova2scots import config, plan  # noqa: E402

KNIFE, GRIP = "#1f6fb4", "#d1642a"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", required=True)
    args = ap.parse_args()
    cfg = config.for_task(config.load(), args.task)
    paths, rep = plan.plan_task(cfg, args.task, log=print)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    sp = cfg.task.sponge
    cx, cy = sp.center_xy
    hx, hy = sp.size_xy[0] / 2, sp.size_xy[1] / 2
    top = float(sp.top_z)
    P = {a: np.asarray(paths[a]["p"], float) for a in ("right", "left")}
    t = np.asarray(paths["right"]["t"], float)
    n = min(len(t), len(P["right"]), len(P["left"]))
    t, P = t[:n], {a: P[a][:n] for a in P}
    fig, ax = plt.subplots(1, 3, figsize=(19, 6.4), gridspec_kw={"width_ratios": [1.15, 1.15, 1.0]})
    names = {"right": ("knife tip", KNIFE), "left": ("gripper tip", GRIP)}
    for k, (i, j, xl, yl, title) in enumerate(((0, 1, "x (mm): knife side  ->  gripper side", "y (mm): far edge  ->  arms",
                                                "Top view"),
                                               (0, 2, "x (mm): knife side  ->  gripper side", "z (mm)",
                                                "Front view (seen from the far edge)"))):
        a_ = ax[k]
        if k == 0:
            a_.add_patch(Rectangle((cx - hx, cy - hy), 2 * hx, 2 * hy, fc="#e9e4d8", ec="#6b6558", lw=1.2, zorder=0))
            a_.text(cx, cy, "sponge", ha="center", va="center", color="#6b6558", fontsize=10)
        else:
            a_.add_patch(Rectangle((cx - hx, top - float(sp.thickness)), 2 * hx, float(sp.thickness), fc="#e9e4d8",
                                   ec="#6b6558", lw=1.2, zorder=0))
            a_.text(cx, top - float(sp.thickness) / 2, "sponge", ha="center", va="center", color="#6b6558", fontsize=10)
        for arm, (label, col) in names.items():
            p = P[arm]
            a_.plot(p[:, i], p[:, j], color=col, lw=1.4, alpha=0.75, label=label)
            low = p[:, 2] <= top + 1.0                                  # at or in the sponge top
            if low.any():
                a_.scatter(p[low, i], p[low, j], s=16, color=col, zorder=3,
                           label=f"{label} at / in the sponge top")
            a_.scatter([p[0, i]], [p[0, j]], s=70, facecolors="white", edgecolors=col, lw=2, zorder=4)
            for tt in np.arange(0.0, t[-1], 5.0)[1:]:                    # time marks every 5 s of the plan
                m = int(np.argmin(np.abs(t - tt)))
                a_.annotate(f"{tt:.0f}s", (p[m, i], p[m, j]), fontsize=7, color=col, xytext=(3, 3),
                            textcoords="offset points")
        a_.set_xlabel(xl)
        a_.set_ylabel(yl)
        a_.set_title(title, loc="left", fontsize=12)
        a_.set_aspect("equal", adjustable="datalim")
        a_.grid(color="#dddddd", lw=0.6)
    ax[0].legend(fontsize=8, loc="upper left", frameon=False)
    for arm, (label, col) in names.items():
        ax[2].plot(t, P[arm][:, 2], color=col, lw=1.6, label=label)
    ax[2].axhline(top, color="#6b6558", lw=1.0, ls="--")
    ax[2].text(t[-1], top + 1.5, "sponge top", ha="right", color="#6b6558", fontsize=8)
    jaw = paths["left"].get("jaw")
    if jaw is not None and np.any(np.asarray(jaw) > 0):
        jaw = np.asarray(jaw, float)[:n]
        op = jaw > 50.0
        ax[2].fill_between(t, 0, 1, where=op, transform=ax[2].get_xaxis_transform(), color=GRIP, alpha=0.10, lw=0)
        ax[2].text(t[op][0], 0.97, " gripper jaws open", transform=ax[2].get_xaxis_transform(), color=GRIP, fontsize=8, va="top")
    ax[2].set_xlabel("plan time (s)")
    ax[2].set_ylabel("tip height z (mm)")
    ax[2].set_title("Tip heights over time", loc="left", fontsize=12)
    ax[2].grid(color="#dddddd", lw=0.6)
    ax[2].legend(fontsize=8, frameon=False, loc="center right")
    fig.suptitle(f"PLAN preview, task {args.task}: {t[-1]:.1f} s of plan (open circles = start; small labels = plan time). "
                 "Nothing simulated or sent.", fontsize=12, x=0.01, ha="left")
    out = config.ROOT / "results" / "plan_preview"
    out.mkdir(parents=True, exist_ok=True)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out / f"{args.task}.png", dpi=130)
    np.savez(out / f"{args.task}.npz", t=t, knife=P["right"], gripper=P["left"])
    print(f"plan preview: {out / (args.task + '.png')}")


if __name__ == "__main__":
    main()

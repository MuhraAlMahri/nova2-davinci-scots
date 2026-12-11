#!/usr/bin/env python3
"""The real-arm results table of the final report (Table 3), computed from the run logs in results/hardware (read only).

For each run: task time, plan duration, smallest gap between the instruments and between the shafts, safety holds and
retracts, share of commands the SCOTS filter changed, tracking error (worst and mean, in normal tracking only) and,
for the cutting tasks, the ticks in which the knife moved inside the sponge while the gripper tip was not on it.

    .venv/bin/python scripts/run_table.py                 # the runs used in the report
    .venv/bin/python scripts/run_table.py results/hardware/t11_demo1_20261201-143253 ...
"""
import json, os, sys
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
REPORT_RUNS = ["swap_demo4_20261201-142736", "probe_demo1_20261201-142936", "t5_demo1_20261201-143121",
               "t11_demo1_20261201-143253", "t10_demo1_20261130-170245", "t11_demo1_20261201-110246",
               "t11_demo1_20261201-120915"]
SPONGE = ((306.3, 406.3), (45.0, 115.0), 30.0)       # x, y extent and top (mm) of the sponge model during those runs


def support(z):
    """(cutting ticks, of them unsupported): the knife moves inside the sponge / the gripper tip is not on the sponge."""
    K, G = z["right_p"], z["left_p"]
    (x0, x1), (y0, y1), top = SPONGE
    cut = (K[:, 0] > x0 - 1) & (K[:, 0] < x1 + 1) & (K[:, 1] >= y0 - 1) & (K[:, 1] <= y1 + 1) & (K[:, 2] <= top + 0.5)
    cut &= np.r_[np.linalg.norm(np.diff(K, axis=0), axis=1) > 0.05, False]
    on = (G[:, 0] > x0) & (G[:, 0] < x1 + 1) & (G[:, 1] >= y0) & (G[:, 1] <= y1) & (G[:, 2] <= top + 0.5)
    return int(cut.sum()), int((cut & ~on).sum())


def row(d):
    s = json.load(open(os.path.join(d, "summary.json")))
    z = np.load(os.path.join(d, "ticks.npz"), allow_pickle=True)
    out = {"run": os.path.basename(d), "time_s": s.get("task_time_s"), "plan_s": s.get("plan_duration_s"),
           "min_gap_mm": s.get("min_tool_gap_mm"), "min_shafts_mm": s.get("min_shaft_shaft_mm"),
           "late_ticks": s.get("late_ticks"), "rejected": s.get("controller_rejections")}
    m = z["right_mode"]
    out["holds"] = int(((m[1:] == "BACKUP_HOLD") & (m[:-1] != "BACKUP_HOLD")).sum())
    out["retracts"] = sum(int(((z[f"{a}_mode"][1:] == "BACKUP_RETRACT") & (z[f"{a}_mode"][:-1] != "BACKUP_RETRACT")).sum())
                          for a in ("right", "left"))
    out["filter_changed_pct"] = round(100 * float(np.mean(z["right_modified"] | z["left_modified"])), 1)
    for a, name in (("right", "knife"), ("left", "gripper")):
        e, nom = z[f"{a}_err"], z[f"{a}_mode"] == "NOMINAL"
        out[f"worst_err_{name}_mm"] = round(float(np.where(nom, e, -1.0).max()), 1)
        out[f"mean_err_{name}_mm"] = round(float(e[nom].mean()), 1)
    out["cutting_ticks"], out["unsupported_ticks"] = support(z)
    return out


def main():
    runs = sys.argv[1:] or [os.path.join(ROOT, "results", "hardware", r) for r in REPORT_RUNS]
    rows = [row(d) for d in runs]
    print("%-30s %7s %6s %8s %10s %7s %8s %8s %13s %12s %12s" % ("run", "time s", "plan s", "min gap", "min shafts", "holds", "retract", "filter %", "worst err k/g", "mean err k/g", "unsupported"))
    for r in rows:
        f = lambda v: "n/r" if v is None else f"{v:.1f}"                     # noqa: E731
        print("%-30s %7s %6s %8s %10s %7d %8d %8.1f %13s %12s %12s" % (
            r["run"], "none" if r["time_s"] is None else f"{r['time_s']:.1f}", f(r["plan_s"]), f(r["min_gap_mm"]), f(r["min_shafts_mm"]),
            r["holds"], r["retracts"], r["filter_changed_pct"], f"{r['worst_err_knife_mm']} / {r['worst_err_gripper_mm']}",
            f"{r['mean_err_knife_mm']} / {r['mean_err_gripper_mm']}", f"{r['unsupported_ticks']} of {r['cutting_ticks']}"))
    return rows


if __name__ == "__main__":
    main()

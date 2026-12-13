#!/usr/bin/env python3
"""The real-arm results table of the final report, computed from the run logs in results/hardware (read only).

For each run: task time, plan duration, the smallest distance between the nearest surfaces of the two tools, between
the two shafts, from a shaft to the camera and to the load-cell plate, and from an instrument housing to anything
(with the pair that came nearest); safety holds and retracts; the share of the SCOTS filter's decisions that changed
the command; the tracking error (worst and mean over the whole run, knife / gripper); the 20 ms ticks in which the
knife moved inside the sponge while the gripper tip was not on it, out of all cutting ticks ("-" for a run in which
the gripper tip is never on the sponge: T1 and T2); late control ticks and rejected commands.

    .venv/bin/python scripts/run_table.py                 # the runs used in the report
    .venv/bin/python scripts/run_table.py results/hardware/<run folder> ...
"""
import json, os, sys
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
REPORT_RUNS = ["swap_demo4_20261212-223413", "probe_demo1_20261212-223642", "t5_demo1_20261212-223914",
               "t12_demo1_20261212-224107"]                # T1, T2, T5, T12: the last run of each task
SPONGE = ((307.8, 356.8), (104.1, 139.1), 82.0)       # x, y extent and top (mm) of the sponge model during those runs


def support(z):
    """(cutting ticks, of them unsupported, ticks with the gripper tip on the sponge): cutting = the knife moves inside
    the sponge; unsupported = cutting while the gripper tip is not on the sponge."""
    K, G = z["right_p"], z["left_p"]
    (x0, x1), (y0, y1), top = SPONGE
    cut = (K[:, 0] > x0 - 1) & (K[:, 0] < x1 + 1) & (K[:, 1] >= y0 - 1) & (K[:, 1] <= y1 + 1) & (K[:, 2] <= top + 0.5)
    cut &= np.r_[np.linalg.norm(np.diff(K, axis=0), axis=1) > 0.05, False]
    on = (G[:, 0] > x0) & (G[:, 0] < x1 + 1) & (G[:, 1] >= y0) & (G[:, 1] <= y1) & (G[:, 2] <= top + 0.5)
    return int(cut.sum()), int((cut & ~on).sum()), int(on.sum())


def row(d):
    s = json.load(open(os.path.join(d, "summary.json")))
    z = np.load(os.path.join(d, "ticks.npz"), allow_pickle=True)
    out = {"run": os.path.basename(d), "time_s": s.get("task_time_s"), "plan_s": s.get("plan_duration_s"),
           "min_gap_mm": s.get("min_tool_gap_mm"), "min_shafts_mm": s.get("min_shaft_shaft_mm"),
           "min_camera_mm": s.get("min_shaft_camera_mm"), "min_plate_mm": s.get("min_shaft_obstacle_mm"),
           "min_housing_mm": s.get("min_housing_mm"), "housing_pair": s.get("min_housing_pair") or "",
           "late_ticks": s.get("late_ticks"), "rejected": s.get("controller_rejections")}
    m = z["right_mode"]
    out["holds"] = int(((m[1:] == "BACKUP_HOLD") & (m[:-1] != "BACKUP_HOLD")).sum())
    out["retracts"] = sum(int(((z[f"{a}_mode"][1:] == "BACKUP_RETRACT") & (z[f"{a}_mode"][:-1] != "BACKUP_RETRACT")).sum())
                          for a in ("right", "left"))
    out["filter_changed_pct"] = round(100 * float(s.get("filter_modified_fraction") or 0.0), 1)   # of the filter's decisions
    for a, name in (("right", "knife"), ("left", "gripper")):
        e = z[f"{a}_err"]                                  # distance of the tip from its plan point, every 20 ms tick
        out[f"worst_err_{name}_mm"] = round(float(e.max()), 1)
        out[f"mean_err_{name}_mm"] = round(float(e.mean()), 1)
    out["cutting_ticks"], out["unsupported_ticks"], out["pressing_ticks"] = support(z)
    return out


def main():
    runs = sys.argv[1:] or [os.path.join(ROOT, "results", "hardware", r) for r in REPORT_RUNS]
    rows = [row(d) for d in runs]
    print("%-30s %7s %6s %8s %7s %7s %7s %8s %6s %8s %8s %13s %12s %12s %5s %9s  %s" % (
        "run", "time s", "plan s", "tool gap", "shafts", "camera", "plate", "housing", "holds", "retract", "filter %",
        "worst err k/g", "mean err k/g", "unsupported", "late", "rejected", "nearest housing pair"))
    for r in rows:
        f = lambda v: "n/r" if v is None else f"{v:.1f}"                     # noqa: E731
        rej = r["rejected"]; rej = sum(rej.values()) if isinstance(rej, dict) else rej
        print("%-30s %7s %6s %8s %7s %7s %7s %8s %6d %8d %8.1f %13s %12s %12s %5s %9s  %s" % (
            r["run"], "none" if r["time_s"] is None else f"{r['time_s']:.1f}", f(r["plan_s"]), f(r["min_gap_mm"]),
            f(r["min_shafts_mm"]), f(r["min_camera_mm"]), f(r["min_plate_mm"]), f(r["min_housing_mm"]), r["holds"],
            r["retracts"], r["filter_changed_pct"],
            f"{r['worst_err_knife_mm']} / {r['worst_err_gripper_mm']}", f"{r['mean_err_knife_mm']} / {r['mean_err_gripper_mm']}",
            f"{r['unsupported_ticks']} of {r['cutting_ticks']}" if r["pressing_ticks"] else "-",   # -: the gripper never presses
            r["late_ticks"], rej, r["housing_pair"]))
    return rows


if __name__ == "__main__":
    main()

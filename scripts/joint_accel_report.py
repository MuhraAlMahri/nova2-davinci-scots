#!/usr/bin/env python3
"""
Joint speed and acceleration the robot actually reached in a run (2026-12-31, "option 5": does the controller's own
ServoJ smoothing keep every joint within 60 deg/s and 360 deg/s^2?).

    python scripts/joint_accel_report.py results/hardware/<run>

Reads feedback.npz (every 8 ms feedback packet, written by run_sim.py on the real / fake controllers) and, for
comparison, servoj_commands.txt (what was sent). Acceleration is the change of joint speed over each 20 ms (one ServoJ
command), from three sources:
    measured   q_actual, differenced (controller time stamps)
    qd_actual  the controller's measured joint speeds
    target     the controller's own joint targets after its ServoJ smoothing (qd_target / qdd_target)
"""

import re
import sys
from pathlib import Path

import numpy as np

VEL_LIMIT, ACC_LIMIT, WINDOW = 60.0, 360.0, 0.02


def _acc_over_window(t, v):
    """|dv| / WINDOW between each sample and the one WINDOW later (nearest), per joint."""
    j = np.searchsorted(t, t + WINDOW)
    ok = j < len(t)
    i, j = np.nonzero(ok)[0], j[ok]
    dt = t[j] - t[i]
    good = (dt > 0.5 * WINDOW) & (dt < 2.0 * WINDOW)          # skip feedback gaps
    return np.abs(v[j[good]] - v[i[good]]) / dt[good, None]


def _line(name, vel, acc):
    vmax, amax = np.abs(vel).max(0), acc.max(0)
    over = int((acc.max(1) > ACC_LIMIT).sum())
    return (f"  {name:10s} speed max {np.round(vmax, 1).tolist()} (worst {vmax.max():.1f}, limit {VEL_LIMIT:g})\n"
            f"  {'':10s} accel max {np.round(amax).astype(int).tolist()} (worst {amax.max():.0f}, limit {ACC_LIMIT:g}; "
            f"{over} of {len(acc)} windows over, p99 {np.percentile(acc.max(1), 99):.0f})")


def commanded(run):
    rows = {}
    path = run / "servoj_commands.txt"
    if not path.exists():
        return rows
    for line in path.read_text().splitlines():
        m = re.match(r"([\d.]+) (\w+) ServoJ\(([^t]*),t=", line)
        if m:
            rows.setdefault(m.group(2), []).append([float(m.group(1))] + [float(x) for x in m.group(3).split(",") if x])
    return {a: np.array(r) for a, r in rows.items()}


def main(run):
    run = Path(run)
    fb = np.load(run / "feedback.npz")
    cmd = commanded(run)
    for arm in fb.files:
        d = fb[arm]
        if len(d) < 10:
            print(f"{arm}: only {len(d)} feedback packets")
            continue
        t = (d[:, 1] - d[0, 1]) / 1000.0                      # controller stamp (ms) -> s
        if not np.all(np.diff(t) > 0):                        # stamp not usable: arrival times
            t = d[:, 0] - d[0, 0]
        keep = np.concatenate([[True], np.diff(t) > 0])       # one row per packet
        d, t = d[keep], t[keep]
        q, qd, qd_t, qdd_t = d[:, 2:8], d[:, 8:14], d[:, 20:26], d[:, 26:32]
        moving = np.abs(qd).max(1) > 0.05
        print(f"{arm}: {len(d)} packets over {t[-1]:.1f} s (median step {1000 * np.median(np.diff(t)):.1f} ms)")
        vel = np.diff(q, axis=0) / np.diff(t)[:, None]
        tv = 0.5 * (t[1:] + t[:-1])
        print(_line("measured", vel, _acc_over_window(tv, vel)))
        if np.any(qd):
            print(_line("qd_actual", qd, _acc_over_window(t, qd)))
        if np.any(qd_t):
            print(_line("target", qd_t, _acc_over_window(t, qd_t)))
            print(f"  {'':10s} qdd_target max {np.round(np.abs(qdd_t).max(0)).astype(int).tolist()}")
        if arm in cmd and len(cmd[arm]) > 3:
            c = cmd[arm]
            cv = np.diff(c[:, 1:], axis=0) / 0.02             # each command is played over t = 0.02 s
            print(_line("sent", cv, np.abs(np.diff(cv, axis=0)) / 0.02))
        print(f"  ({int(moving.sum())} of {len(d)} packets moving)")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ".")

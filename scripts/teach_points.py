#!/usr/bin/env python3
"""
Base registration by touching setup points with the instrument tips (Block 6). READ ONLY: it reads the arms' feedback
(port 30004) and the wrist read-back, and never commands anything. The operator moves the arm by hand (nova2: Enable,
Drag on).

    source /opt/ros/humble/setup.bash        # (a fresh lab terminal already has it) for the wrist read-back
    python scripts/teach_points.py --robots lab               # touch the points with both arms, fit, report
    python scripts/teach_points.py --robots lab --write       # ... and write the base poses into config/params.yaml
    python scripts/teach_points.py --samples results/registration/<time>/samples.json [--write]   # re-solve saved touches

For each arm and each point: put the tip on the point (wrist held straight by the fork's gripper node in locked mode),
press Enter; the tip is averaged over 0.25 s. 's' skips a point, 'r' redoes the last one. At least 3 points per arm.
Outputs: results/registration/<time>/ (samples.json, report.md).
"""

import argparse
import json
import re
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import nova2scots  # noqa: E402,F401
from nova2scots import config, registration as reg  # noqa: E402
from nova2scots.arm import Arm  # noqa: E402
from nova2scots.mjscene import ARMS  # noqa: E402


def record(robot, arm, seconds=0.25):
    """Mean tip in the robot's OWN base frame + the joints/wrist used, over `seconds` of feedback."""
    a = Arm(robot.cfg, arm)
    tips, qs, ths = [], [], []
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        p = robot.readers[arm].latest
        th = robot.theta(arm)
        tips.append(a.tip_base(p["q"], th))
        qs.append(p["q"])
        ths.append(th)
        time.sleep(0.01)
    tips = np.array(tips)
    return {"tip_base": tips.mean(0).tolist(), "spread_mm": float(np.max(np.ptp(tips, axis=0))),
            "q": np.mean(qs, 0).tolist(), "theta": np.mean(ths, 0).tolist()}


def teach(cfg, robot, arms, points, require_wrist=True):
    samples = {a: {} for a in arms}
    for a in arms:
        print(f"\n=== {a.upper()} arm ({'knife' if a == 'right' else 'gripper'}): nova2 -> select {a} -> Enable -> Drag on")
        i = 0
        while i < len(points):
            p = points[i]
            ans = input(f"  [{i + 1}/{len(points)}] touch: {p['what']}\n      Enter = record, s = skip, r = redo previous: ").strip().lower()
            if ans == "s":
                i += 1
                continue
            if ans == "r" and i > 0:
                i -= 1
                samples[a].pop(points[i]["name"], None)
                continue
            if require_wrist:
                w = robot.wrist
                arr = w.arrival[a] if (w is not None and w.available) else None
                fresh = arr is not None and time.monotonic() - arr <= cfg.timing.wrist_max_age
                if not fresh or not w.calibration[a]:
                    print("      NOT recorded: no fresh wrist read-back / calibration for this arm (the tip can be up "
                          "to 42 mm off with an unknown wrist). Start its *_gripper_node in locked mode (runbook step 8).")
                    continue
            s = record(robot, a)
            if s["spread_mm"] > 1.0:
                print(f"      the tip moved {s['spread_mm']:.1f} mm while recording: hold still and redo (r)")
            samples[a][p["name"]] = s
            print(f"      recorded tip (base frame) {np.round(s['tip_base'], 1).tolist()} mm")
            i += 1
    return samples


def solve(cfg, samples, points):
    by_name = {p["name"]: p for p in points}
    fits = {}
    for a, s in samples.items():
        names = [n for n in s if n in by_name]
        if len(names) < 3:
            print(f"{a}: only {len(names)} points: at least 3 needed")
            continue
        B, W = [s[n]["tip_base"] for n in names], [by_name[n]["world"] for n in names]
        fit = reg.fit_base(B, W)
        ok, notes = reg.verdict(fit, names, B, W)
        fits[a] = dict(fit, names=names, ok=ok, notes=notes)
    return fits


def report(cfg, fits):
    lines = [f"# Base registration ({time.strftime('%Y-%m-%d %H:%M')})", ""]
    for a, f in fits.items():
        old = config_pose(cfg, a)
        lines += [f"## {a} arm", "",
                  f"- base xy {np.round(f['xy'], 1).tolist()} mm, z {f['z']:.1f} mm, yaw {f['yaw_deg']:.2f} deg, tilt "
                  f"{f['tilt_deg']:.2f} deg (config before: xy {np.round(old[0], 1).tolist()}, z {old[1]:.1f}, yaw {old[2]:.2f})",
                  f"- residuals: rms {f['rms']:.1f} mm, max {f['max']:.1f} mm "
                  f"({', '.join(f'{n} {r:.1f}' for n, r in zip(f['names'], f['residuals']))})",
                  f"- verdict: {'OK' if f['ok'] else 'NOT OK'}"] + [f"  - {n}" for n in f["notes"]] + [""]
    return "\n".join(lines)


def config_pose(cfg, arm):
    from nova2scots.geometry import base_pose
    T = base_pose(cfg, arm)
    return T[:2, 3].tolist(), float(T[2, 3]), float(np.degrees(np.arctan2(T[1, 0], T[0, 0])))


def write_config(fits, path=config.CONFIG_PATH):
    """Replace the base-pose values in config/params.yaml (comments kept), mark the registration."""
    text = Path(path).read_text()
    stamp = time.strftime("%Y-%m-%d")
    rms = max(f["rms"] for f in fits.values())
    vals = {"right_base_xy": f"[{fits['right']['xy'][0]:.1f}, {fits['right']['xy'][1]:.1f}]",
            "base_z": f"{fits['right']['z']:.1f}",
            "right_base_yaw_deg": f"{fits['right']['yaw_deg']:.3f}",
            "left_base_xy": f"[{fits['left']['xy'][0]:.1f}, {fits['left']['xy'][1]:.1f}]",
            "left_base_z": f"{fits['left']['z']:.1f}",
            "left_base_yaw_deg": f"{fits['left']['yaw_deg']:.3f}",
            "status": "registered", "date": stamp, "rms_mm": f"{rms:.1f}"}
    for key, val in vals.items():
        pat = re.compile(rf"^(\s+{key}:\s*)([^#\n]*?)(\s*#.*)?$", re.M)
        if not pat.search(text):
            raise KeyError(f"{key} not found in {path}")
        note = f"# registered {stamp} (scripts/teach_points.py)" if key not in ("status", "date", "rms_mm") else None
        text = pat.sub(lambda m: m.group(1) + val + ("  " + note if note else (m.group(3) or "")), text, count=1)
    Path(path).write_text(text)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robots", choices=("lab", "fake"), default="lab")
    ap.add_argument("--arms", nargs="+", choices=ARMS, default=list(ARMS))
    ap.add_argument("--samples", help="re-solve a saved samples.json instead of touching")
    ap.add_argument("--write", action="store_true", help="write the fitted base poses into config/params.yaml (only if OK)")
    args = ap.parse_args()
    cfg = config.load()
    points = reg.default_points(cfg)
    out = config.ROOT / "results" / "registration" / time.strftime("%Y%m%d-%H%M%S")
    if args.samples:
        samples = json.loads(Path(args.samples).read_text())["samples"]
    else:
        from nova2scots import live
        from nova2scots.fake import IPS
        ips = {a: (IPS[a] if args.robots == "fake" else cfg.arms[a].ip) for a in ARMS}
        robot = live.LiveRobot(cfg, ips, require_marker=args.robots == "lab")
        try:
            print("READ ONLY: this tool never moves the robots. Move each arm by hand (nova2: Enable, Drag on).")
            samples = teach(cfg, robot, args.arms, points, require_wrist=args.robots == "lab")
        finally:
            robot.close()
    out.mkdir(parents=True, exist_ok=True)
    (out / "samples.json").write_text(json.dumps({"points": points, "samples": samples}, indent=1))
    fits = solve(cfg, samples, points)
    text = report(cfg, fits)
    (out / "report.md").write_text(text)
    print("\n" + text + f"\n(saved in {out})")
    if args.write:
        if set(fits) != set(ARMS) or not all(f["ok"] for f in fits.values()):
            raise SystemExit("not written: both arms need an OK fit (see the verdicts above)")
        write_config(fits)
        print(f"written to {config.CONFIG_PATH}: robots.* base poses, registration.status = registered. Rerun the "
              "simulation (scripts/run_sim.py --task swap, --inject all) before any hardware run.")


if __name__ == "__main__":
    main()

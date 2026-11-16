#!/usr/bin/env python3
"""
Touch check (READ ONLY, never moves the robots): how far the model's tip height is from a real surface.

The operator drags the knife (or gripper) tip by hand until it JUST touches each surface point (nova2: select the arm,
Enable, Drag on; instrument node in locked mode so the wrist is straight and read back), keeping the instrument about
as it is held during the tasks. For each touch the tool computes the model's tip in the world (registered base, PDF
tip, measured wrist) and compares its height with the surface height in the config (sponge top 66 mm, plate top 32 mm).

    .venv/bin/python scripts/touch_check.py                 # knife: 4 T2 probe points + sponge centre + plate corner
    .venv/bin/python scripts/touch_check.py --arm left      # the gripper

model z - surface z > 0: the model thinks the tip is HIGHER than it is (a task planned "6 mm above" is lower in reality);
< 0: the model thinks it is LOWER (the real tip stays higher than planned, as in the 2026-11-16 T2 run).
Results: results/touch_check/<time>/touches.json and summary.md.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import nova2scots  # noqa: E402,F401
from nova2scots import config  # noqa: E402
from nova2scots.arm import Arm  # noqa: E402
from nova2scots.geometry import base_pose  # noqa: E402
from teach_points import teach  # noqa: E402


def points(cfg):
    sp, f = cfg.task.sponge, cfg.task.frame
    top, plate = float(sp.top_z), float(f.plate_z[1])
    out = [{"name": f"sponge_probe_{i + 1}", "world": [x, y, top],
            "what": f"SPONGE TOP at T2 probe point {i + 1} ({x:g}, {y:g}) - back-left corner of the sponge; just touch"}
           for i, (x, y) in enumerate(cfg.tasks.probe.probe.points)]
    out.append({"name": "sponge_centre", "world": [sp.center_xy[0], sp.center_xy[1], top],
                "what": "SPONGE TOP at its centre; just touch, do not press"})
    out.append({"name": "plate_back_knife", "world": [f.origin_xy[0] + f.rim / 2, f.origin_xy[1] + f.outer_xy[1] - f.rim / 2, plate],
                "what": "PLATE TOP surface near its back corner on the knife side (on the plate rim, not in the window)"})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm", choices=("right", "left"), default="right")
    ap.add_argument("--robots", choices=("lab", "fake"), default="lab")
    args = ap.parse_args()
    cfg = config.load()
    pts = points(cfg)
    from nova2scots import live
    from nova2scots.fake import IPS
    ips = {a: (IPS[a] if args.robots == "fake" else cfg.arms[a].ip) for a in ("right", "left")}
    robot = live.LiveRobot(cfg, ips, require_marker=args.robots == "lab")
    try:
        print("READ ONLY: this tool never moves the robots. Drag the tip by hand until it JUST touches each point.")
        samples = teach(cfg, robot, [args.arm], pts, require_wrist=args.robots == "lab")[args.arm]
    finally:
        robot.close()
    arm = Arm(cfg, args.arm)
    T = base_pose(cfg, args.arm)
    rows = []
    for p in pts:
        s = samples.get(p["name"])
        if not s:
            continue
        tip = T[:3, :3] @ np.asarray(s["tip_base"]) + T[:3, 3]
        from nova2scots.vendor import kinematics as kin
        R = kin.flange_pose(np.asarray(s["q"], float))[:3, :3]
        tilt = float(np.degrees(np.arccos(np.clip((np.trace(arm.R_flange.T @ R) - 1) / 2, -1, 1))))
        rows.append({"name": p["name"], "surface_z": p["world"][2], "model_tip": tip.round(1).tolist(),
                     "dz_model_minus_surface": round(float(tip[2] - p["world"][2]), 1),
                     "dxy_from_point": round(float(np.linalg.norm(tip[:2] - p["world"][:2])), 1),
                     "tilt_vs_held_deg": round(tilt, 1)})
    out = config.ROOT / "results" / "touch_check" / time.strftime("%Y%m%d-%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    (out / "touches.json").write_text(json.dumps({"arm": args.arm, "points": pts, "samples": samples, "rows": rows}, indent=1))
    lines = [f"# Touch check, {args.arm} arm ({time.strftime('%Y-%m-%d %H:%M')})", "",
             "| point | surface z | model tip (world) | model z - surface z | xy off the point | tilt vs held |",
             "|---|---|---|---|---|---|"]
    lines += [f"| {r['name']} | {r['surface_z']:g} | {r['model_tip']} | **{r['dz_model_minus_surface']:+.1f} mm** | "
              f"{r['dxy_from_point']:.1f} mm | {r['tilt_vs_held_deg']:.1f} deg |" for r in rows]
    sp = [r["dz_model_minus_surface"] for r in rows if r["name"].startswith("sponge")]
    pl = [r["dz_model_minus_surface"] for r in rows if r["name"].startswith("plate")]
    if sp:
        lines += ["", f"Sponge top: model z - real z = {np.mean(sp):+.1f} mm on average (range {min(sp):+.1f} .. {max(sp):+.1f})."]
    if pl:
        lines += [f"Plate top: {np.mean(pl):+.1f} mm. If the plate agrees (~0) but the sponge does not, the sponge top height "
                  "in the config is off; if both are off by the same amount, the tip / base height is."]
    (out / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n" + "\n".join(lines) + f"\n\n(saved: {out})")


if __name__ == "__main__":
    main()

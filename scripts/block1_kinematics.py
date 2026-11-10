#!/usr/bin/env python3
"""Block 1: PDF tips vs our earlier TCP measurements, wrist sensitivity, and what the tip-error allowance
does to the safety margins."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from nova2scots import config, instrument as ins  # noqa: E402

cfg = config.load()
geo = {arm: ins.Geometry.from_config(cfg, arm) for arm in ins.ARMS}
tip = {arm: ins.tip_offset(arm, geo[arm]) for arm in ins.ARMS}
ref = cfg["reference_measurements"]

print("CAD tips, wrist straight (flange frame, mm):")
for arm in ins.ARMS:
    print(f"  {arm:5s} ({cfg['arms'][arm]['instrument']:7s} e = {geo[arm].e:4.1f}): {np.round(tip[arm], 2).tolist()}")

right_cal = np.array(ref["right_tcp_2026_10_09"]["offset"][:3])
shaft = ins.shaft_direction_flange("right", geo["right"])
gripper_right = ins.tip_offset("right", ins.Geometry(**{**geo["right"].__dict__, "e": geo["left"].e}))
for name, cad in (("CAD knife", tip["right"]), ("CAD gripper on the right", gripper_right)):
    dvec = right_cal - cad
    print(f"\nright 2026-10-09 calibration {right_cal.round(2).tolist()} vs {name}:")
    print(f"  difference {dvec.round(2).tolist()} mm, |d| = {np.linalg.norm(dvec):.1f} mm, "
          f"along the shaft {dvec @ shaft:+.1f} mm, across {np.linalg.norm(dvec - (dvec @ shaft) * shaft):.1f} mm")
hyp = np.array(ref["left_turned_box_hypothesis"]["offset"])
print(f"\nleft CAD gripper vs 'box turned 180 deg' hypothesis {hyp.round(2).tolist()}: "
      f"|d| = {np.linalg.norm(tip['left'] - hyp):.1f} mm")

lim = cfg["instrument"]["wrist_limits_deg"]
print("\nWrist sensitivity (tip displacement from the straight wrist):")
for arm in ins.ARMS:
    g = geo[arm]
    full = ins.wrist_tip_displacement(arm, g, np.radians(lim["pitch"]), np.radians(lim["yaw"]))
    per_deg = ins.wrist_tip_displacement(arm, g, np.radians(1.0), np.radians(1.0), n=11)
    print(f"  {arm:5s}: {per_deg:.2f} mm for 1 deg of pitch and yaw, {full:.1f} mm over the full limits")

# Margins (same formulas as the rob8501 safety layer; camera 5 mm, cell 5 mm, free 30 mm/s, sponge 10 mm/s,
# delta 0.1 s, d_max 25 mm, R_sep 30 mm; these sections join the config in the safety blocks)
cam, cell, v_free, v_sponge, dt, d_max, r_sep = 5.0, 5.0, 30.0, 10.0, 0.1, 25.0, 30.0
print("\nTip-error allowance -> margins:")
print(f"  {'allowance':>10} {'keep-out infl.':>15} {'depth infl.':>12} {'usable depth':>13} {'tip-tip thresh.':>16}")
for name, e in (("verified", cfg["tip_error"]["verified"]), ("CAD", cfg["tip_error"]["cad"])):
    infl, infl_d = e + cam + cell + v_free * dt, e + cam + cell + v_sponge * dt
    print(f"  {name:>8} {e:3.0f} {infl:12.1f} mm {infl_d:9.1f} mm {d_max - infl_d:10.1f} mm {r_sep + 2 * e:13.1f} mm")

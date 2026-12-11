#!/usr/bin/env python3
"""
Touch check (READ ONLY, never moves the robots): how far the model's tip height is from a real surface.

The operator drags the knife (or gripper) tip by hand until it JUST touches each surface point (nova2: select the arm,
Enable, Drag on; instrument node in locked mode so the wrist is straight and read back), keeping the instrument about
as it is held during the tasks. For each touch the tool computes the model's tip in the world (registered base, PDF
tip, measured wrist) and compares its height with the surface height in the config (sponge top 66 mm, plate top 32 mm).

    .venv/bin/python scripts/touch_check.py                 # knife: 4 T2 probe points + sponge centre + plate corner
    .venv/bin/python scripts/touch_check.py --arm left      # the gripper: its T6 hold point (+-2 cm), centre, plate
    .venv/bin/python scripts/touch_check.py --corners       # knife on the 4 sponge-top corners: its real position
    .venv/bin/python scripts/touch_check.py --corners --arm left   # the same corners with the gripper: both arms must agree
    .venv/bin/python scripts/touch_check.py --platform      # the black load-cell plate behind the sponge: corners + tallest part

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


def table_point(cfg, side):
    """A rigid reference touch: the frame plate's back corner on that arm's side, or (frame removed, 2026-11-19) the
    TABLE top 3 cm beside the sponge on that side (side -1 = knife / left, +1 = gripper / right)."""
    sp, f = cfg.task.sponge, cfg.task.frame
    if f.get("present", True):
        x = f.origin_xy[0] + (f.outer_xy[0] - f.rim / 2 if side > 0 else f.rim / 2)
        return {"name": "plate_back_" + ("gripper" if side > 0 else "knife"),
                "world": [x, f.origin_xy[1] + f.outer_xy[1] - f.rim / 2, float(f.plate_z[1])],
                "what": "PLATE TOP near its back corner on the " + ("GRIPPER" if side > 0 else "KNIFE") + " side (on the rim)"}
    x = sp.center_xy[0] + side * (sp.size_xy[0] / 2 + 30.0)
    return {"name": "table_" + ("gripper" if side > 0 else "knife"), "world": [x, sp.center_xy[1], 0.0],
            "what": "TABLE TOP (on the cloth), 3 cm " + ("right" if side > 0 else "left") + " of the sponge (seen from the front), "
                    "level with its middle; just touch"}


def gripper_points(cfg):
    """Gripper (left arm): where it holds the sponge in T6 / T3, the sponge centre, the plate on its side."""
    sp, f = cfg.task.sponge, cfg.task.frame
    top, plate = float(sp.top_z), float(f.plate_z[1])
    hx, hy = cfg.tasks.t6.cut.hold_xy
    cx, cy = sp.center_xy
    return [{"name": "sponge_hold_t6", "world": [hx, hy, top],
             "what": f"SPONGE TOP where the gripper holds in T6 ({hx:g}, {hy:g}): ~6 mm in from the sponge's RIGHT edge "
                     "(seen from the front), middle front-to-back; just touch, do not press"},
            {"name": "sponge_hold_front", "world": [hx, hy - 20.0, top],
             "what": "SPONGE TOP 2 cm in front of the previous point (same distance from the right edge); just touch"},
            {"name": "sponge_hold_back", "world": [hx, hy + 20.0, top],
             "what": "SPONGE TOP 2 cm behind the first point (same distance from the right edge); just touch"},
            {"name": "sponge_centre", "world": [cx, cy, top], "what": "SPONGE TOP at its centre; just touch, do not press"},
            table_point(cfg, side=+1)]


def points(cfg):
    sp, f = cfg.task.sponge, cfg.task.frame
    top, plate = float(sp.top_z), float(f.plate_z[1])
    out = [{"name": f"sponge_probe_{i + 1}", "world": [x, y, top],
            "what": f"SPONGE TOP at T2 probe point {i + 1} ({x:g}, {y:g}) - back-left corner of the sponge; just touch"}
           for i, (x, y) in enumerate(cfg.tasks.probe.probe.points)]
    out.append({"name": "sponge_centre", "world": [sp.center_xy[0], sp.center_xy[1], top],
                "what": "SPONGE TOP at its centre; just touch, do not press"})
    out.append(table_point(cfg, side=-1))
    return out


def corner_points(cfg):
    sp = cfg.task.sponge
    cx, cy = sp.center_xy
    hx, hy = sp.size_xy[0] / 2, sp.size_xy[1] / 2
    names = (("front_knife", -1, -1, "FRONT corner on the KNIFE side"), ("front_gripper", 1, -1, "FRONT corner on the GRIPPER side"),
             ("back_gripper", 1, 1, "BACK corner (pole side) on the GRIPPER side"), ("back_knife", -1, 1, "BACK corner on the KNIFE side"))
    return [{"name": f"sponge_corner_{n}", "world": [cx + sx * hx, cy + sy * hy, float(sp.top_z)],
             "what": f"SPONGE TOP, {w}: put the tip ON the sponge just inside that corner (about 3 mm in from both "
                     "edges), just touching"} for n, sx, sy, w in names]


# The load-cell plate as it stands since 2026-11-25 (user photo): 7 cm behind the sponge, x centred on it by eye.
PLATFORM_TAPE = {"front_y": 325.0, "center_x": 365.0}


def platform_points(cfg):
    """The plate's top just inside its 4 corners (s = skip a corner the tip cannot reach) and the tallest part on it."""
    W = float(cfg.task.frame.outer_xy[0])
    x0, x1, y0 = PLATFORM_TAPE["center_x"] - W / 2, PLATFORM_TAPE["center_x"] + W / 2, PLATFORM_TAPE["front_y"]
    D = float(cfg.task.frame.outer_xy[1])
    top = float(cfg.task.frame.plate_z[1])
    names = (("front_knife", x0, y0, "FRONT corner on the KNIFE side"), ("front_gripper", x1, y0, "FRONT corner on the GRIPPER side"),
             ("back_gripper", x1, y0 + D, "BACK corner on the GRIPPER side (s = skip if the tip cannot reach)"),
             ("back_knife", x0, y0 + D, "BACK corner on the KNIFE side (s = skip if the tip cannot reach)"))
    pts = [{"name": f"plate_corner_{n}", "world": [x, y, top],
            "what": f"BLACK PLATE TOP, {w}: put the tip ON the plate just inside that corner (about 3 mm in from both "
                    "edges), just touching"} for n, x, y, w in names]
    pts.append({"name": "plate_tallest", "world": [PLATFORM_TAPE["center_x"], y0 + D / 2, top],
                "what": "the TALLEST part standing on the plate (the slider / white block): its highest point, just touching"})
    # 2026-11-27: the slider block's four sides (its footprint was an estimate): the tip against each vertical face
    for name, w in (("front", "FRONT face (toward the sponge)"), ("back", "BACK face (toward the camera pole)"),
                    ("knife", "KNIFE-side face (left, seen from the front)"), ("gripper", "GRIPPER-side face (right)")):
        pts.append({"name": f"slider_{name}", "world": [PLATFORM_TAPE["center_x"], y0 + D / 2, top + 15.0],
                    "what": f"the slider block's {w}: the tip just touching that face about half-way up, at its "
                            "outermost point (s = skip if the tip cannot reach it)"})
    return pts


def pole_points(cfg):
    """2026-12-11 (user: T1 came close to the camera pole): the pole's faces at two heights (position, thickness, lean)
    and the camera unit's lowest point, front face and both ends. Every point may be skipped (s)."""
    t = cfg.task
    px, py = t.camera_pole.center_xy
    r = float(t.camera_pole.radius)
    cz = float(t.camera.underside_z)
    cy = py - float(t.camera.offset)
    pts = []
    for h, z in (("LOW, about 10 cm above the table", 100.0), ("HIGH, as high as the tip reaches comfortably", 300.0)):
        tag = "low" if z < 200 else "high"
        pts += [{"name": f"pole_front_{tag}", "world": [px, py - r, z],
                 "what": f"CAMERA POLE, the face TOWARD THE SPONGE (front), {h}: the tip just touching the pole"},
                {"name": f"pole_knife_{tag}", "world": [px - r, py, z],
                 "what": f"CAMERA POLE, the KNIFE-side face (left, seen from the front), {h}: the tip just touching"},
                {"name": f"pole_gripper_{tag}", "world": [px + r, py, z],
                 "what": f"CAMERA POLE, the GRIPPER-side face (right), {h}: the tip just touching"}]
    pts += [{"name": "camera_lowest", "world": [px, cy, cz],
             "what": "CAMERA unit, its LOWEST point (underside): the tip just touching it from below"},
            {"name": "camera_front", "world": [px, cy - 45.0, cz + 30.0],
             "what": "CAMERA unit, its point NEAREST THE SPONGE / the arms' work area (front face or lens rim): just touching"},
            {"name": "camera_knife_end", "world": [px - 70.0, cy, cz + 30.0],
             "what": "CAMERA unit, its outermost point on the KNIFE side (left end): just touching"},
            {"name": "camera_gripper_end", "world": [px + 70.0, cy, cz + 30.0],
             "what": "CAMERA unit, its outermost point on the GRIPPER side (right end): just touching"},
            {"name": "camera_top", "world": [px, cy, cz + 90.0],
             "what": "CAMERA unit or its bracket, the HIGHEST point (s = skip if out of reach): just touching"}]
    return pts


def fit_pole(cfg, rows):
    """Pole centre / diameter / lean and the camera's extents from the touches (tips on the surfaces)."""
    R = {r["name"]: np.asarray(r["model_tip"], float) for r in rows}
    out = {"touched": sorted(R)}
    levels = {}
    for tag in ("low", "high"):
        f, k, g = (R.get(f"pole_{n}_{tag}") for n in ("front", "knife", "gripper"))
        d = {}
        if k is not None and g is not None:
            d["center_x"], d["diameter"] = round(float((k[0] + g[0]) / 2), 1), round(float(g[0] - k[0]), 1)
        elif f is not None:
            d["center_x"] = round(float(f[0]), 1)
        if f is not None:
            rad = d["diameter"] / 2 if "diameter" in d else float(cfg.task.camera_pole.radius)
            d["front_y"], d["center_y"], d["z"] = round(float(f[1]), 1), round(float(f[1] + rad), 1), round(float(f[2]), 1)
        elif k is not None and g is not None:
            d["center_y"], d["z"] = round(float((k[1] + g[1]) / 2), 1), round(float((k[2] + g[2]) / 2), 1)
        if d:
            levels[tag] = d
    out["pole"] = levels
    if "low" in levels and "high" in levels and all(k in levels[t] for t in levels for k in ("center_x", "center_y", "z")):
        dz = levels["high"]["z"] - levels["low"]["z"]
        if dz > 20:
            out["pole_lean_mm_per_100mm"] = [round((levels["high"][k] - levels["low"][k]) / dz * 100.0, 1) for k in ("center_x", "center_y")]
    cam = {k[7:]: [round(float(v), 1) for v in R[k]] for k in R if k.startswith("camera_")}
    if cam:
        P = np.array(list(cam.values()))
        out["camera"] = dict(cam, touched_lo=[round(float(v), 1) for v in P.min(axis=0)], touched_hi=[round(float(v), 1) for v in P.max(axis=0)])
    out["config"] = {"pole_center_xy": list(cfg.task.camera_pole.center_xy), "pole_radius": float(cfg.task.camera_pole.radius),
                     "camera_underside_z": float(cfg.task.camera.underside_z), "camera_offset": float(cfg.task.camera.offset),
                     "camera_size": list(cfg.task.camera.size), "camera_arm_z": float(cfg.task.camera.arm_z)}
    return out


def fit_platform(rows):
    """Plate footprint (front edge, x extent, depth if the back was reached), top and tallest point from the touches
    (tips ~3 mm inside the corners)."""
    pts = {r["name"].replace("plate_corner_", ""): np.asarray(r["model_tip"], float) for r in rows
           if r["name"].startswith("plate_corner_")}
    if not {"front_knife", "front_gripper"} <= set(pts):
        return None
    fk, fg = pts["front_knife"], pts["front_gripper"]
    along = fg - fk
    fit = {"front_y": round(float((fk[1] + fg[1]) / 2 - 3.0), 1), "x": [round(float(fk[0] - 3.0), 1), round(float(fg[0] + 3.0), 1)],
           "yaw_deg": round(float(np.degrees(np.arctan2(along[1], along[0]))), 1),
           "plate_top_z": round(float(np.mean([p[2] for p in pts.values()])), 1)}
    backs = [pts[k] for k in ("back_knife", "back_gripper") if k in pts]
    if backs:
        fit["back_y"] = round(float(np.mean([b[1] for b in backs]) + 3.0), 1)
    tall = [r for r in rows if r["name"] == "plate_tallest"]
    if tall:
        fit["tallest"] = [round(float(v), 1) for v in tall[0]["model_tip"]]
    side = {r["name"][len("slider_"):]: np.asarray(r["model_tip"], float) for r in rows if r["name"].startswith("slider_")}
    if side:                                   # the faces as touched (the tip's centre: about 1 mm outside the face)
        fit["slider_faces"] = {k: round(float(v[1] if k in ("front", "back") else v[0]), 1) for k, v in side.items()}
    return fit


def fit_sponge(cfg, rows):
    """Sponge centre, yaw and top from the 4 corner touches (tips ~3 mm inside the corners)."""
    pts = {r["name"].replace("sponge_corner_", ""): np.asarray(r["model_tip"], float) for r in rows if r["name"].startswith("sponge_corner_")}
    if len(pts) < 4:
        return None
    c = np.mean(list(pts.values()), axis=0)
    along = (pts["front_gripper"] + pts["back_gripper"]) / 2 - (pts["front_knife"] + pts["back_knife"]) / 2     # +x edge direction
    yaw = float(np.degrees(np.arctan2(along[1], along[0])))
    size_x = float(np.linalg.norm(along[:2])) + 6.0
    size_y = float(np.linalg.norm(((pts["back_gripper"] + pts["back_knife"]) - (pts["front_gripper"] + pts["front_knife"]))[:2] / 2)) + 6.0
    return {"center_xy": c[:2].round(1).tolist(), "top_z": round(float(c[2]), 1), "yaw_deg": round(yaw, 1),
            "size_xy_measured": [round(size_x, 1), round(size_y, 1)], "size_xy_config": list(cfg.task.sponge.size_xy),
            "top_z_spread": round(float(np.ptp([p[2] for p in pts.values()])), 1)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm", choices=("right", "left"), default="right")
    ap.add_argument("--corners", action="store_true", help="touch the 4 sponge-top corners: fits the sponge's real position")
    ap.add_argument("--platform", action="store_true", help="touch the black load-cell plate's corners and its tallest part")
    ap.add_argument("--pole", action="store_true", help="touch the camera pole's faces and the camera unit: their real position")
    ap.add_argument("--robots", choices=("lab", "fake"), default="lab")
    args = ap.parse_args()
    cfg = config.load()
    pts = (corner_points(cfg) if args.corners else platform_points(cfg) if args.platform else pole_points(cfg) if args.pole
           else gripper_points(cfg) if args.arm == "left" else points(cfg))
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
    pl = [r["dz_model_minus_surface"] for r in rows if r["name"].startswith(("plate", "table")) and r["name"] != "plate_tallest"]
    # (the slider_* face touches are positions, not heights: not averaged here)
    if sp:
        lines += ["", f"Sponge top: model z - real z = {np.mean(sp):+.1f} mm on average (range {min(sp):+.1f} .. {max(sp):+.1f})."]
    if pl:
        lines += [f"Plate / table top: {np.mean(pl):+.1f} mm. If it agrees (~0) but the sponge does not, the sponge top height "
                  "in the config is off; if both are off by the same amount, the tip / base height is."]
    fit = fit_sponge(cfg, rows) if args.corners else None
    if fit:
        lines += ["", f"Sponge from the corners: centre {fit['center_xy']} (config {list(cfg.task.sponge.center_xy)}), top z "
                  f"{fit['top_z']} (config {cfg.task.sponge.top_z:g}; corner spread {fit['top_z_spread']} mm), yaw "
                  f"{fit['yaw_deg']} deg, size {fit['size_xy_measured']} (config {fit['size_xy_config']})."]
        (out / "sponge_fit.json").write_text(json.dumps(fit, indent=1))
        if args.robots == "lab":                 # L17 belief: a touch measurement corrects the sponge-pose belief
            from nova2scots.belief import SpongeBelief
            bel = SpongeBelief.load(cfg)
            bel.correct([*fit["center_xy"], fit["top_z"]], cfg.belief.sigma_touch, note=f"corner touches, {args.arm} arm")
            bel.save()
            lines += ["", f"Sponge belief updated: mean {[round(v, 1) for v in bel.mean]} mm, sigma "
                          f"{[round(v, 2) for v in bel.sigma]} mm (results/sponge_belief.json)."]
    pf = fit_platform(rows) if args.platform else None
    if pf:
        lines += ["", f"Plate from the touches: front edge y {pf['front_y']}, x {pf['x']}, back edge y {pf.get('back_y', 'not reached')}, "
                      f"yaw {pf['yaw_deg']} deg, plate top z {pf['plate_top_z']}, tallest part {pf.get('tallest', 'not touched')}, "
                      f"slider faces (front / back y, knife / gripper x) {pf.get('slider_faces', 'not touched')}."]
        (out / "platform_fit.json").write_text(json.dumps(pf, indent=1))
    po = fit_pole(cfg, rows) if args.pole else None
    if po:
        lines += ["", f"Camera pole from the touches: {po['pole']} (config: centre {po['config']['pole_center_xy']}, radius "
                      f"{po['config']['pole_radius']:g}); lean per 100 mm of height (x, y): {po.get('pole_lean_mm_per_100mm', 'needs both heights')}.",
                  f"Camera from the touches: {po.get('camera', 'not touched')} (config: underside z {po['config']['camera_underside_z']:g}, "
                  f"{po['config']['camera_offset']:g} mm in front of the pole, size {po['config']['camera_size']})."]
        (out / "pole_fit.json").write_text(json.dumps(po, indent=1))
    (out / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n" + "\n".join(lines) + f"\n\n(saved: {out})")


if __name__ == "__main__":
    main()

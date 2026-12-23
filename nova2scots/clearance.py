"""
Clearances between the instruments and the setup (world frame, mm), used by the viewer and the run summary.

    c = clearances(cfg, tips={"right": p, "left": p}, shafts={"right": (tip, end), "left": (tip, end)})
    c["tip_tip"], c["shaft_shaft"], c["keepout"]["right"]["load cells +x"], c["shaft_pole"]["left"],
    c["shaft_camera"]["right"]

keepout = signed distance of each tip to each RAW keep-out box (the real geometry, not inflated: > 0 is
clear, < 0 inside); shaft_* = surface distances (shaft radius subtracted).
segment_closest is copied from rob8501_safe_teleop/safe_teleop/monitors.py (this group, 2026-11).
"""

import numpy as np

from . import geometry


def segment_closest(p1, q1, p2, q2):
    """(distance, closest point on p1-q1, closest point on p2-q2) (Ericson, Real-Time Collision Detection 5.1.9)."""
    p1, q1, p2, q2 = (np.asarray(v, float) for v in (p1, q1, p2, q2))
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    c, b = d1 @ r, d1 @ d2
    if a <= 1e-12 and e <= 1e-12:
        return float(np.linalg.norm(r)), p1, p2
    if a <= 1e-12:
        s, t = 0.0, np.clip(f / e, 0.0, 1.0)
    elif e <= 1e-12:
        s, t = np.clip(-c / a, 0.0, 1.0), 0.0
    else:
        denom = a * e - b * b
        s = np.clip((b * f - c * e) / denom, 0.0, 1.0) if denom > 1e-12 else 0.0
        t = (b * s + f) / e
        if t < 0.0:
            t, s = 0.0, np.clip(-c / a, 0.0, 1.0)
        elif t > 1.0:
            t, s = 1.0, np.clip((b - c) / a, 0.0, 1.0)
    c1, c2 = p1 + d1 * s, p2 + d2 * t
    return float(np.linalg.norm(c1 - c2)), c1, c2


def segment_box(p, q, box, n=400):
    """Distance (mm) from segment p-q to an axis-aligned box, sampled every |pq|/n (shafts: < 1.5 mm steps)."""
    pts = np.asarray(p, float) + np.linspace(0.0, 1.0, n + 1)[:, None] * (np.asarray(q, float) - p)
    return float(np.max([0.0, box.distance(pts).min()]))


def clearances(cfg, tips, shafts, housing_R=None):
    r = cfg.instrument.shaft_radius
    pole = cfg.task.camera_pole
    pole_seg = (np.array([*pole.center_xy, pole.z[0]]), np.array([*pole.center_xy, pole.z[1]]))
    keep = geometry.build_world(cfg, "right").keepouts                  # raw boxes: same for both arms
    out = {"tip_tip": float(np.linalg.norm(np.asarray(tips["right"]) - tips["left"])),
           "shaft_shaft": segment_closest(*shafts["right"], *shafts["left"])[0] - 2 * r,
           "keepout": {a: {b.name: float(b.distance(tips[a])) for b in keep} for a in tips},
           "shaft_pole": {a: segment_closest(*shafts[a], *pole_seg)[0] - r - pole.radius for a in shafts},
           "shaft_camera": {a: segment_box(*shafts[a], geometry.camera_box(cfg)) - r for a in shafts}}
    obs = geometry.obstacles(cfg)
    plat = geometry.platform_boxes(cfg)
    if obs or plat:              # T9: shaft to each obstacle rod (surface); 2026-11-25: the load-cell plate
        out["shaft_obstacle"] = {a: min([segment_closest(*shafts[a], *o["seg"])[0] - r - o["radius"] for o in obs]
                                        + [segment_box(*shafts[a], b) - r for b in plat])
                                 for a in shafts}
    from . import housing                                  # 2026-12-12: the instrument housings (nova2scots/housing.py)
    hd = housing.distances(cfg, shafts, housing_R) if len(shafts) == 2 else []
    out["housing"] = {name: d for name, d in hd}
    return out


# ---------------------------------------------------------------- shared physics and geometry (2026-12-22)
# The robot model's stopping physics and the shaft / housing distance cases, used by BOTH the planner (coop.py, its own
# clearances: SCOTS keeps the distances by itself) and the runtime monitors (monitors.py, the independent backup).
# Measurements and formulas only: no thresholds here; each user applies its own.

def braking(speed, cfg):
    """Distance (mm) covered while braking from `speed` (mm/s) at the arm's deceleration model.b_decel."""
    c = max(0.0, float(speed))
    return c * c / (2.0 * cfg.model.b_decel)


def delay_spread(cfg):
    """How far the two tips may end up from their delay-predicted positions: 2 * w_max * tau (model p_dot = u + w)."""
    return 2.0 * cfg.model.w_max * cfg.timing.tau


def closing_speed(a, b, u_a, u_b):
    """Speed (mm/s) at which points a and b approach each other under velocities u_a, u_b (0 if apart)."""
    d = np.asarray(a, float) - np.asarray(b, float)
    n = np.linalg.norm(d)
    if n < 1e-9:
        return 0.0
    return max(0.0, -float(d @ (np.asarray(u_a, float) - np.asarray(u_b, float))) / n)


def tool_pair(name):
    """True for a shaft / housing case between the two instruments (shaft-shaft, housing-housing, a housing to the
    other arm's shaft); False for a case with an obstacle."""
    return name in ("shaft-shaft", "housing-housing") or name.endswith(" shaft")


def shaft_cases(cfg, shaft_right, shaft_left, u_right=None, u_left=None, housing_R=None):
    """[(name, surface distance mm, closing speed mm/s)]: the two shafts, each shaft to the camera pole, the camera,
    the load-cell plate and the task obstacles, and the instrument housings (housing.py) to all of these and to each
    other. The tool orientation is held, so a shaft translates with its tip velocity u (default: at rest)."""
    from .geometry import camera_box, obstacles, platform_boxes
    t = cfg.task.camera_pole
    r = cfg.instrument.shaft_radius
    cam = camera_box(cfg)
    plat = platform_boxes(cfg)
    zero = np.zeros(3)
    ur = zero if u_right is None else np.asarray(u_right, float)
    ul = zero if u_left is None else np.asarray(u_left, float)
    pole = (np.array([*t.center_xy, t.z[0]]), np.array([*t.center_xy, t.z[1]]))
    d, c1, c2 = segment_closest(*shaft_right, *shaft_left)
    cases = [("shaft-shaft", d - 2 * r, closing_speed(c1, c2, ur, ul))]
    for name, shaft, u in (("right shaft-pole", shaft_right, ur), ("left shaft-pole", shaft_left, ul)):
        d, c1, c2 = segment_closest(*shaft, *pole)
        cases.append((name, d - r - t.radius, closing_speed(c1, c2, u, zero)))
        side = name.split()[0]
        cases.append((f"{side} shaft-camera", segment_box(*shaft, cam) - r, float(np.max(np.abs(u)))))
        for b in plat:                                            # 2026-11-25: the load-cell plate behind the sponge
            cases.append((f"{side} shaft-{b.name}", segment_box(*shaft, b) - r, float(np.max(np.abs(u)))))
        for o in obstacles(cfg):                                  # upright rods (the pencil)
            d, c1, c2 = segment_closest(*shaft, *o["seg"])
            cases.append((f"{side} shaft-{o['name']}", d - r - o["radius"], closing_speed(c1, c2, u, zero)))
    from . import housing
    for name, d in housing.distances(cfg, {"right": shaft_right, "left": shaft_left}, housing_R):
        u_rel = (float(np.max(np.abs(ur))) + float(np.max(np.abs(ul)))) if ("shaft" in name.split("-")[1] or name == "housing-housing") \
            else float(np.max(np.abs(ur if name.startswith("right") else ul)))
        cases.append((name, d, u_rel))
    return cases

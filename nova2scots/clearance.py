"""
Clearances between the instruments and the rig (world frame, mm), used by the viewer and the run summary.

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

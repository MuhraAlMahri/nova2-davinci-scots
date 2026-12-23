"""
Base registration from touched points (Block 6; the way the Franka setup recorded its task points on the real robots).

The operator drags each instrument tip onto known setup points: the four top corners of the frame plate, then the
camera pole's face. For each arm this module fits the base pose in the world frame: yaw about z, translation, plus a
tilt report. The fit is RIGHT-HANDED and rigid only, so a setup laid out as the mirror image of the config cannot fit: the
asymmetric point (the camera pole) then shows a large residual.

    pts = default_points(cfg)                          # [{name, world, what}]
    fit = fit_base(base_points, world_points)          # base_points: tips in the robot's OWN base frame
    fit -> {"xy", "z", "yaw_deg", "tilt_deg", "residuals", "rms", "max"}
"""

import numpy as np

CHECK_MM = 10.0          # residual above this: re-touch that point
REJECT_MM = 20.0         # above this: wrong corner, slipped touch, or the layout does not match the config


def default_points(cfg):
    """World points to touch, in order. Frame corners are named by the ARM side (knife / gripper), not by the viewer's
    left / right, so a mirrored view cannot mislabel them."""
    f, pole = cfg.task.frame, cfg.task.camera_pole
    x0, y0 = f.origin_xy
    w, d = f.outer_xy
    top = f.plate_z[1]
    knife_x, gripper_x = x0, x0 + w                     # world x grows from the knife side toward the gripper side
    pts = [
        {"name": "frame_front_knife", "world": [knife_x, y0, top],
         "what": "frame plate, TOP surface, outer corner at the FRONT on the KNIFE-arm side"},
        {"name": "frame_front_gripper", "world": [gripper_x, y0, top],
         "what": "frame plate, TOP surface, outer corner at the FRONT on the GRIPPER-arm side"},
        {"name": "frame_back_gripper", "world": [gripper_x, y0 + d, top],
         "what": "frame plate, TOP surface, outer corner at the BACK (camera-pole side) on the GRIPPER-arm side"},
        {"name": "frame_back_knife", "world": [knife_x, y0 + d, top],
         "what": "frame plate, TOP surface, outer corner at the BACK on the KNIFE-arm side"},
        {"name": "pole_front", "world": [pole.center_xy[0], pole.center_xy[1] - pole.radius, 150.0],
         "what": "camera pole, the side FACING THE SPONGE, 15 cm above the table top (tip touching the pole)"},
    ]
    return pts


def fit_base(base_points, world_points):
    """Rigid fit world = Rz(yaw) @ base + t (least squares; yaw from the xy Procrustes, z from the mean). Also a full
    3D rotation fit for the tilt report. Needs >= 3 points, not all on one line."""
    B = np.asarray(base_points, float)
    W = np.asarray(world_points, float)
    if len(B) < 3:
        raise ValueError("need at least 3 touched points")
    bc, wc = B.mean(0), W.mean(0)
    Bx, Wx = B[:, :2] - bc[:2], W[:, :2] - wc[:2]
    yaw = np.arctan2(np.sum(Bx[:, 0] * Wx[:, 1] - Bx[:, 1] * Wx[:, 0]), np.sum(Bx[:, 0] * Wx[:, 0] + Bx[:, 1] * Wx[:, 1]))
    R = np.array([[np.cos(yaw), -np.sin(yaw), 0.0], [np.sin(yaw), np.cos(yaw), 0.0], [0.0, 0.0, 1.0]])
    t = wc - R @ bc
    res = np.linalg.norm((B @ R.T + t) - W, axis=1)
    # tilt: full proper rotation (Kabsch, det +1); the angle between its z axis and the world z
    H = (B - bc).T @ (W - wc)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R3 = Vt.T @ D @ U.T
    tilt = float(np.degrees(np.arccos(np.clip(R3[2, 2], -1.0, 1.0))))
    return {"xy": [float(t[0]), float(t[1])], "z": float(t[2]), "yaw_deg": float(np.degrees(yaw)), "tilt_deg": tilt,
            "residuals": [float(r) for r in res], "rms": float(np.sqrt(np.mean(res ** 2))), "max": float(res.max())}


def verdict(fit, names, base_points=None, world_points=None):
    """Plain-language checks of a fit. With the points, a leave-one-out check names a single bad point (the least-
    squares fit spreads one bad point's error over all of them)."""
    out = []
    bad = [(n, r) for n, r in zip(names, fit["residuals"]) if r > CHECK_MM]
    for n, r in bad:
        out.append(f"{n}: residual {r:.1f} mm > {CHECK_MM:g} mm: " + ("re-touch it" if r <= REJECT_MM else
                   "wrong point or the setup differs from the config"))
    if bad and base_points is not None and len(names) >= 4:
        B, W = np.asarray(base_points, float), np.asarray(world_points, float)
        for k, n in enumerate(names):
            keep = [i for i in range(len(names)) if i != k]
            sub = fit_base(B[keep], W[keep])
            if sub["max"] > CHECK_MM:
                continue
            yaw = np.radians(sub["yaw_deg"])
            R = np.array([[np.cos(yaw), -np.sin(yaw), 0.0], [np.sin(yaw), np.cos(yaw), 0.0], [0.0, 0.0, 1.0]])
            r = float(np.linalg.norm(R @ B[k] + [*sub["xy"], sub["z"]] - W[k]))
            if r > REJECT_MM:
                out.append(f"all points but {n} fit (max {sub['max']:.1f} mm); {n} is {r:.0f} mm off")
                if n == "pole_front":
                    out.append("the frame fits but the camera pole does not: the pole is probably on the OTHER side of "
                               "the frame than the config says (the mirrored layout seen in the photos): fix "
                               "task.camera_pole / camera")
    if fit["tilt_deg"] > 2.0:
        out.append(f"base tilt {fit['tilt_deg']:.1f} deg > 2 deg: check the touched heights (the model assumes level bases)")
    ok = fit["max"] <= REJECT_MM and fit["rms"] <= CHECK_MM and fit["tilt_deg"] <= 2.0
    return ok, out

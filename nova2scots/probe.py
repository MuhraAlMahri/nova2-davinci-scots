"""
T2 dry version (tasks.probe, mode: probe): the knife visits 2-4 sponge points in order while the gripper assists;
at each point the knife descends to the LOWEST CERTIFIED height above that point and goes straight back up. It does
not enter the sponge: with the current error budget (tip 8 mm CAD, sponge pose 5, cell 5, one step 1) the safety
controller's depth limit lies above the sponge top (README, 2026-11-16).

    paths = probe_paths(cfg, task)        # {arm: {p, u, t}}, world mm, 0.1 s nodes, whole mm per axis per step

Per point: (1) TRANSFER, both arms at the same time (straight lines, constant speed, same duration; every step
moves, since a hold is not certified in every cell): knife to (px, py, hover_z), gripper to an assist position
85-100 mm from the point where it may hold still (certified zero input); (2) PROBE: knife straight down at 1 mm per
step (10 mm/s, the sponge-zone speed) to the lowest height whose whole descent AND whole ascent are certified by
the knife's safety controller, then straight back up (no stop at the bottom); the gripper holds. At the end both
return to the start. plan.check then checks the whole sequence like any plan (tips, shafts, pole, camera,
keep-outs, IK, joint limits, every input certified).

Where the knife can probe (2026-11-16 map, held tool orientation, CAD tips): over the sponge only its back-left
corner (x ~301-317, y ~284-299), down to z 72 (6 mm above the top); elsewhere the knife arm's reach limits leave no
certified way down and back up.
"""

import numpy as np

from .geometry import arm_offset

ARMS = ("right", "left")
UP = np.array([0.0, 0.0, 1.0])


def _certified(ctrl, cfg, arm, x, u):
    safe = ctrl.safe_inputs(np.asarray(x, float) + arm_offset(cfg, arm))
    return bool(len(safe)) and bool(np.any(np.all(np.isclose(safe, u), axis=1)))


def lowest_certified_z(cfg, ctrl, xy, top_z, floor_z, dt=0.1):
    """The lowest z (whole mm) above (x, y) such that every 1 mm step down from top_z to it AND every 1 mm step back
    up to top_z is certified for the knife (inputs (0, 0, -/+10)). None if no step down is."""
    down, up = np.array([0.0, 0.0, -10.0]), np.array([0.0, 0.0, 10.0])
    best = None
    z = float(top_z)
    while z > floor_z and _certified(ctrl, cfg, "right", (xy[0], xy[1], z), down):
        low = z - 1.0
        if all(_certified(ctrl, cfg, "right", (xy[0], xy[1], zz), up) for zz in np.arange(low, top_z, 1.0)):
            best = low
        z -= 1.0
    return best


def assist_position(cfg, ctrl, point, pr):
    """The configured assist position if the gripper may hold still there (certified zero input), else the nearest
    candidate 85-100 mm from the point (directions -30..180 deg, assist_z) where it may."""
    zero = np.zeros(3)
    base = np.array([point[0] + pr.assist_offset_xy[0], point[1] + pr.assist_offset_xy[1], pr.assist_z])
    cands = [base] + [np.array([point[0] + r * np.cos(a), point[1] + r * np.sin(a), pr.assist_z])
                      for r in (88.0, 85.0, 92.0, 96.0, 100.0) for a in np.radians(np.arange(-30, 181, 5))]
    cands = [np.round(c) for c in cands]
    for c in sorted(cands, key=lambda c: float(np.linalg.norm(c - base))):
        if _certified(ctrl, cfg, "left", c, zero):
            return c
    return None


# ------------------------------------------------------------------ T3 dry: grasp (hold) and cut
# ------------------------------------------------------------------ side cuts (T3, T5-T8): bent wrists, jaws
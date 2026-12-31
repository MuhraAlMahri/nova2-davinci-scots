"""
The instrument HOUSING (the box + sterile adapter at the top of each shaft) as a collision body (user 2026-12-12:
"make sure the housing is also protected with obstacle avoidance"). Until then only the tips (SCOTS keep-outs) and the
exposed shafts (monitors.shafts) were checked; the housing was checked by hand.

The housing is the box  instrument.housing.size (x1, y1)  x  instrument.housing.z (along the shaft axis z1)  around
frame {1}; its top face centre is the shaft's housing end (Arm.shaft()[1]). With instrument.housing.parts (measured
2026-12-31: a stepped box, the mount part on the flange face and the narrower part the shaft leaves) it is those
boxes instead, each [x1 lo, x1 hi, y1 lo, y1 hi, z1 lo, z1 hi] in frame {1} (mm). It is represented by points on
every face (a grid every <= 12 mm; with points 12 mm apart a body is at most 6 mm closer to a face than the nearest
point, sqrt(d^2 + 6^2) - d over: 1.7 mm at 10 mm).

    R = held_R(cfg)[arm]                      world rotation of frame {1} with the task's held tool orientation
    R = frame_R(arm_obj, q)                   the same for any joints (the slow moves do not hold the orientation)
    pts = points(cfg, end, R)                 surface points (world, mm) of the housing whose shaft end is `end`
    d = box_distance(cfg, P, end, R)          distance of points P to that housing box
    cases = distances(cfg, shafts, R)         [(name, surface distance mm)]: each housing to the pole, the camera, the
                                              plate, the obstacles, the other arm's shaft and the other arm's housing

Used by monitors.shafts (so: the collaborative planner's margins, the plan check, lean search and the run-time gate)
and by clearance.clearances (the slow moves' path check, the run summary).
NOT covered: the arm links themselves (elbow, forearm) against the setup or the other arm.
"""

import json

import numpy as np

from . import instrument as ins

_CACHE = {}
N_LEN = 24


def held_R(cfg):
    key = json.dumps([cfg["arms"], cfg["robots"]], sort_keys=True, default=str)
    if key not in _CACHE:
        from .arm import Arm
        out = {}
        for arm in ins.ARMS:
            A = Arm(cfg, arm)
            out[arm] = A.R_yaw @ A.R_flange @ ins.T01(arm, A.geo)[:3, :3]
        _CACHE[key] = out
    return _CACHE[key]


def pivot_R(cfg, shafts):
    """{arm: world rotation of frame {1}} for pivoting tools (rcm): the held rotation turned by the smallest rotation
    that takes its shaft axis z1 to the shaft's direction (housing end -> tip), as the pivot IK does."""
    from .rcm import _rot_between
    out = {}
    for arm, (tip, end) in shafts.items():
        Rh = held_R(cfg)[arm]
        d = np.asarray(tip, float) - np.asarray(end, float)
        out[arm] = _rot_between(Rh[:, 2], d / np.linalg.norm(d)) @ Rh
    return out


def frame_R(arm_obj, q):
    from .vendor import kinematics as kin
    return arm_obj.R_yaw @ kin.flange_pose(q)[:3, :3] @ ins.T01(arm_obj.name, arm_obj.geo)[:3, :3]


STEP = 12.0                     # mm, the surface points' spacing


def parts(cfg):
    """The housing's boxes [x1 lo, x1 hi, y1 lo, y1 hi, z1 lo, z1 hi] in frame {1} (mm): instrument.housing.parts, else
    the one box size x z centred on the shaft axis."""
    h = cfg["instrument"]["housing"]
    if h.get("parts"):
        return [np.asarray(p, float) for p in h["parts"]]
    hx, hy = float(h["size"][0]) / 2.0, float(h["size"][1]) / 2.0
    return [np.array([-hx, hx, -hy, hy, float(h["z"][0]), float(h["z"][1])])]


def _surface(b):
    """Points on the six faces of box b (frame {1}), a grid every <= STEP mm."""
    ax = [np.linspace(b[2 * k], b[2 * k + 1], max(2, int(np.ceil((b[2 * k + 1] - b[2 * k]) / STEP)) + 1))
          for k in range(3)]
    out = []
    for k in range(3):
        i, j = [m for m in range(3) if m != k]
        A, B = np.meshgrid(ax[i], ax[j], indexing="ij")
        for v in (b[2 * k], b[2 * k + 1]):
            P = np.empty((A.size, 3))
            P[:, k], P[:, i], P[:, j] = v, A.ravel(), B.ravel()
            out.append(P)
    return np.unique(np.round(np.vstack(out), 6), axis=0)


_SURF = {}


def _local(cfg):
    """Surface points of the housing in frame {1}, origin moved to the shaft's housing end (0, 0, housing.z[1])."""
    key = json.dumps([p.tolist() for p in parts(cfg)] + [float(cfg["instrument"]["housing"]["z"][1])])
    if key not in _SURF:
        P = np.vstack([_surface(b) for b in parts(cfg)])
        P[:, 2] -= float(cfg["instrument"]["housing"]["z"][1])
        _SURF[key] = P
    return _SURF[key]


def points(cfg, end, R):
    return np.asarray(end, float) + _local(cfg) @ np.asarray(R, float).T


def box_distance(cfg, P, end, R):
    loc = (np.atleast_2d(P) - np.asarray(end, float)) @ np.asarray(R, float)        # in frame {1}, origin at the end
    loc[:, 2] += float(cfg["instrument"]["housing"]["z"][1])
    out = None
    for b in parts(cfg):
        lo, hi = b[0::2], b[1::2]
        d = np.linalg.norm(np.maximum(np.maximum(lo - loc, loc - hi), 0.0), axis=1)
        out = d if out is None else np.minimum(out, d)
    return out


def _pts_seg(P, a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    ab = b - a
    L = float(ab @ ab)
    t = np.clip(((P - a) @ ab) / L, 0.0, 1.0) if L > 1e-12 else np.zeros(len(P))
    return np.linalg.norm(P - (a + t[:, None] * ab), axis=1)


def distances(cfg, shafts, R=None):
    """[(name, surface distance)] for both arms; shafts = {arm: (tip, housing end)} in the world frame."""
    from .geometry import camera_box, obstacles, platform_boxes
    if R is None and (cfg.get("rcm") or {}).get("enabled"):
        R = pivot_R(cfg, shafts)                 # the tool pivots: frame {1} turned with each shaft (no roll)
    R = held_R(cfg) if R is None else R
    r = float(cfg["instrument"]["shaft_radius"])
    pole = cfg.task.camera_pole
    pole_seg = (np.array([*pole.center_xy, pole.z[0]]), np.array([*pole.center_xy, pole.z[1]]))
    cam, plat, obs = camera_box(cfg), platform_boxes(cfg), obstacles(cfg)
    P = {a: points(cfg, shafts[a][1], R[a]) for a in shafts}
    out = []
    for a in shafts:
        out.append((f"{a} housing-pole", float(_pts_seg(P[a], *pole_seg).min() - pole.radius)))
        out.append((f"{a} housing-camera", float(max(0.0, cam.distance(P[a]).min()))))
        for b in plat:
            out.append((f"{a} housing-{b.name}", float(max(0.0, b.distance(P[a]).min()))))
        for o in obs:
            out.append((f"{a} housing-{o['name']}", float(_pts_seg(P[a], *o["seg"]).min() - o["radius"])))
        for o_arm in shafts:
            if o_arm != a:
                out.append((f"{a} housing-{o_arm} shaft", float(_pts_seg(P[a], *shafts[o_arm]).min() - r)))
    arms = list(shafts)
    if len(arms) == 2:
        a, b = arms
        out.append(("housing-housing", float(min(box_distance(cfg, P[a], shafts[b][1], R[b]).min(),
                                                 box_distance(cfg, P[b], shafts[a][1], R[a]).min()))))
    return out

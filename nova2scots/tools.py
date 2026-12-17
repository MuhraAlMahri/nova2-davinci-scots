"""
Tool-to-tool separation by the instruments' real shapes (user 2026-11-30: "you know the knife and gripper dimensions
and angles: the safety distance should be 4 mm between the nearest points of the two end effectors", in place of the
46 mm tip-to-tip bubble = R_sep 30 + both tip errors).

Each instrument is its true chain  housing end -> wrist (pitch joint) -> yaw joint -> tip  (PDF kinematics, the task's
held wrist angles and the held tool orientation), every link a capsule of the shaft radius (4 mm; the blade is 7 mm
wide, the closed jaws 4.4). The orientation is held along a plan, so the chain is the tip plus constant offsets.

    gap        surface distance between the two chains (mm)
    threshold  monitors.tool_separation_R (4 mm of real gap) + both tip errors (8 + 8 with the CAD tips) = 20 mm

Used by the plan check, the collaborative planner's margins and the runtime's tip-separation monitor. The slow move to
the start (hardware.goto_start) does not hold the orientation: it keeps the old tip-to-tip limit.
"""

import json

import numpy as np

from . import instrument as ins
from .config import tip_error

_CACHE = {}


def bodies(cfg):
    """{arm: (4, 3) offsets from the tip of [housing end, wrist, yaw joint, tip]} in world axes, and the radius."""
    key = json.dumps([cfg["arms"], cfg["instrument"], cfg["robots"]], sort_keys=True, default=str)
    if key not in _CACHE:
        from .arm import Arm
        out = {}
        for arm in ins.ARMS:
            A = Arm(cfg, arm)
            g, th = A.geo, A.theta_held
            T1 = ins.T01(arm, g)
            T2 = T1 @ ins.T12(th[0], g)
            T3 = T2 @ ins.T23(th[1], g)
            T4 = T3 @ ins.T34(th[2], g)
            pts = np.array([(T1 @ [0.0, 0.0, cfg["instrument"]["housing"]["z"][1], 1.0])[:3], T2[:3, 3], T3[:3, 3], T4[:3, 3]])
            out[arm] = (A.R_yaw @ A.R_flange @ (pts - T4[:3, 3]).T).T
        _CACHE[key] = (out, float(cfg["instrument"]["shaft_radius"]))
    return _CACHE[key]


def threshold(cfg):
    e = cfg["monitors"].get("tool_tip_error")     # 2026-12-12 (user): a task's own tip allowance per tool for the tool-to-tool
    if e is not None:                             # distance (tasks.<t>.tool_tip_error; T12: 3 mm each -> 10 mm), after touch
        return float(cfg["monitors"]["tool_separation_R"]) + 2.0 * float(e)      # measurements of both tips in the task's pose
    return float(cfg["monitors"]["tool_separation_R"]) + tip_error(cfg, "right") + tip_error(cfg, "left")


def _seg_seg(P0, P1, a, b):
    """Distance between each segment P0[i]-P1[i] and the one segment a-b (sampled along both, exact to the other)."""
    t = np.linspace(0.0, 1.0, 9)
    P = P0[:, None, :] + (P1 - P0)[:, None, :] * t[None, :, None]
    Q = a[None, :] + (b - a)[None, :] * t[:, None]
    ab = b - a
    L = float(ab @ ab)
    tq = np.clip(((P - a) @ ab) / L, 0.0, 1.0) if L > 1e-12 else np.zeros(P.shape[:2])
    d1 = np.linalg.norm(P - (a + tq[..., None] * ab), axis=2).min(1)
    u = P1 - P0
    uu = np.maximum(np.einsum("nj,nj->n", u, u), 1e-12)
    tp = np.clip(np.einsum("nkj,nj->nk", Q[None, :, :] - P0[:, None, :], u) / uu[:, None], 0.0, 1.0)
    d2 = np.linalg.norm(Q[None, :, :] - (P0[:, None, :] + tp[..., None] * u[:, None, :]), axis=2).min(1)
    return np.minimum(d1, d2)


def gap_many(cfg, D):
    """Surface distance between the two instruments for each relative tip position D[i] = right tip - left tip."""
    off, r = bodies(cfg)
    D = np.atleast_2d(np.asarray(D, float))
    R, L = off["right"], off["left"]
    out = np.full(len(D), np.inf)
    for i in range(3):
        for j in range(3):
            out = np.minimum(out, _seg_seg(D + R[i], D + R[i + 1], L[j], L[j + 1]))
    return out - 2.0 * r


def gap(cfg, p_right, p_left):
    return float(gap_pairs(cfg, p_right, p_left)[0])


def gap_pairs(cfg, P_right, P_left):
    """Surface distance between the two instruments for tip positions P_right[i], P_left[i] (world mm; either may be
    a single point). With a fixed tool orientation it depends only on the difference (gap_many). With a pivoting tool
    (rcm, task_setups/rcm) each tool's orientation follows its tip: the straight-wrist chain is the segment from the
    tip back along the shaft through the pivot point to the housing end."""
    PR, PL = np.atleast_2d(np.asarray(P_right, float)), np.atleast_2d(np.asarray(P_left, float))
    PR, PL = np.broadcast_arrays(PR, PL)
    if not (cfg.get("rcm") or {}).get("enabled"):
        return gap_many(cfg, PR - PL)
    r = float(cfg["instrument"]["shaft_radius"])
    seg = {}
    for arm, P in (("right", PR), ("left", PL)):
        port = np.asarray(cfg["rcm"]["arms"][arm]["port"], float)
        d = P - port
        d = d / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
        seg[arm] = (P - pivot_chain_length(cfg, arm) * d, P)          # (housing end, tip)
    return _seg_seg_pairs(*seg["right"], *seg["left"]) - 2.0 * r


def pivot_chain_length(cfg, arm):
    """Tip to housing end along the shaft with the wrist straight (mm): shaft c + links d + e, minus the housing's
    top along z1."""
    g = ins.Geometry.from_config(cfg, arm)
    return g.c + g.d + g.e - float(cfg["instrument"]["housing"]["z"][1])


def _seg_seg_pairs(A0, A1, B0, B1, n=33):
    """Distance between segments A0[i]-A1[i] and B0[i]-B1[i] (sampled along each, exact to the other)."""
    t = np.linspace(0.0, 1.0, n)

    def one_way(P0, P1, Q0, Q1):
        P = P0[:, None, :] + (P1 - P0)[:, None, :] * t[None, :, None]
        ab = Q1 - Q0
        L = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
        s = np.clip(np.einsum("ikj,ij->ik", P - Q0[:, None, :], ab) / L[:, None], 0.0, 1.0)
        return np.linalg.norm(P - (Q0[:, None, :] + s[..., None] * ab[:, None, :]), axis=2).min(axis=1)
    return np.minimum(one_way(A0, A1, B0, B1), one_way(B0, B1, A0, A1))

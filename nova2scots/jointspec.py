"""
Joint limits IN the SCOTS specification (user 2026-12-30: "scots itself outputs actions that always stay within joint
limits"; no filter after the controller). Per arm, on the controller's own grid (arm base frame, mm):

    joint speed   a (cell, input u) pair is admissible only if every joint's speed |dq_j/dt| <= v_s anywhere in the
                  cell and its neighbours (the commanded tip can be up to a cell off the measured one), with
                  v_s = plan_margin * min(max_vel, max_acc * delta / 2).
    acceleration  with every certified input under v_s, ANY switch between two certified inputs (a hold included)
                  changes a joint's speed by <= 2 v_s <= max_acc * delta: within max_acc over one SCOTS step,
                  whatever input the runtime or the planner picks next. (No input history in the state: a 6D grid
                  would be needed for a tighter bound.)
    pivot (rcm)   the shaft's sideways correction at the port (rcm.lateral, its own SCOTS controller, any input up
                  to its u_max per axis) turns the joints too: its worst share (sum over the two lateral axes of
                  u_max |dq_j/dl_k|, over the same block) is taken off each joint's budget first.
    singularity   a cell is a keep-out unless the arm's IK exists at all 8 corners of it and its neighbours, without
                  a jump (a branch change), and every corner passes Arm.singularity_ok (|J3|, J5, condition number).

How: IK at every grid node (cell corner, one cell of margin), seeded from the neighbour; dq/dx along each axis from
the edges between nodes (eta apart); per cell and axis the largest |dq_j/dx_i| over the edges of the 3x3x3 cells
around it, B[cell, i, j] (deg/mm); then |dq_j/dt| <= sum_i |u_i| B[cell, i, j] (a bound, signs ignored).
Cached in results/cache/jointspec/<arm>_<config hash>.npz.
"""

import copy
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .config import ROOT

CACHE = ROOT / "results" / "cache" / "jointspec"
VERSION = 3                         # 3: singular = a corner of the cell itself; 2: + the pivot's sideways correction (rcm.lateral inputs)
LAT_STEP_MM = 0.5                   # mm, finite-difference step of the sideways offset at the pivot
JUMP_DEG = 12.0                     # a joint change > this over one 2.5 mm edge: another IK branch (as rcm.py)


def enabled(cfg):
    jl = cfg.get("joint_limits")
    return bool(jl) and bool(jl.get("in_spec", True))


def speed_bound(cfg):
    """v_s (deg/s): the joint-speed bound every certified input keeps."""
    jl = cfg.joint_limits
    m = float(jl.get("plan_margin", 0.9))
    return m * min(float(jl.max_vel_deg_s), float(jl.max_acc_deg_s2) * float(cfg.timing.delta) / 2.0)


def _slab(args):
    """IK over one z layer of nodes, seeded along x then y from q_start (each node from its neighbour)."""
    cfg, arm, xs, ys, z = args
    from .arm import Arm
    A = Arm(cfg, arm)
    nx, ny = len(xs), len(ys)
    Q = np.full((nx, ny, 6), np.nan)
    Lq = np.full((nx, ny, 2, 6), np.nan)        # deg per mm of sideways offset at the pivot (rcm), per lateral axis
    sing = np.zeros((nx, ny), bool)
    row_seed = None
    for j, y in enumerate(ys):
        seed = row_seed
        for i, x in enumerate(xs):
            p = np.array([x, y, z])
            cand = []
            for s_ in ([seed] if seed is not None else []) + ([Q[i, j - 1]] if j and not np.isnan(Q[i, j - 1, 0]) else []) \
                    + [A.q_start]:
                q = A.ik(p, np.asarray(s_, float))
                if q is not None:
                    cand.append(np.asarray(q, float))
                    break
            if not cand:
                seed = None
                continue
            q = cand[0]
            Q[i, j] = q
            sing[i, j] = A.singularity_ok(q)
            if A.pivot is not None:
                for k in range(2):
                    lat = [0.0, 0.0]
                    lat[k] = LAT_STEP_MM
                    ql = A.ik(p, q, lateral=tuple(lat))
                    if ql is not None and np.max(np.abs(ql - q)) <= JUMP_DEG:
                        Lq[i, j, k] = (np.asarray(ql, float) - q) / LAT_STEP_MM
            seed = q
            if i == 0:
                row_seed = q
    return Q, sing, Lq


def node_ik(cfg, arm, lb, eta, steps, log=print, workers=None):
    """Joints (deg) and singularity_ok at the cell corners, one cell of margin: nodes lb - 1.5 eta + k eta."""
    axes = [lb[d] - 1.5 * eta[d] + eta[d] * np.arange(steps[d] + 3) for d in range(3)]
    jobs = [(cfg, arm, axes[0], axes[1], z) for z in axes[2]]
    t0 = time.monotonic()
    with ProcessPoolExecutor(max_workers=workers) as ex:
        out = list(ex.map(_slab, jobs))
    Q = np.stack([o[0] for o in out], axis=2)          # (nx, ny, nz, 6)
    S = np.stack([o[1] for o in out], axis=2)
    L = np.stack([o[2] for o in out], axis=2)          # (nx, ny, nz, 2, 6)
    log(f"  {arm}: joint spec, IK at {Q.shape[0] * Q.shape[1] * Q.shape[2]} nodes in {time.monotonic() - t0:.0f} s")
    return Q, S, L


def lateral_bounds(L, steps, pivot):
    """LB[cell, joint] (deg/mm): sum over the two lateral axes of the largest |dq_j/dl_k| at the nodes of the cell's
    3x3x3 block (zeros without a pivot; inf where the sideways IK failed)."""
    n = np.asarray(steps)
    if not pivot:
        return np.zeros((int(np.prod(n)), 6))
    A = np.abs(L)
    A[np.isnan(A)] = np.inf
    M = np.zeros(tuple(n) + (2, 6))
    for k0 in range(4):
        for k1 in range(4):
            for k2 in range(4):
                M = np.maximum(M, A[k0:k0 + n[0], k1:k1 + n[1], k2:k2 + n[2]])
    return M.sum(axis=-2).reshape((int(np.prod(n)), 6), order="F")


def cell_bounds(Q, S, eta, steps):
    """B[cell, axis, joint] (deg/mm) over the 3x3x3 cells around each cell, and bad[cell] (no IK, a branch jump,
    or a singular corner anywhere in that block). Cells in flat order (dimension 0 fastest)."""
    n = np.asarray(steps)
    B = np.zeros(tuple(n) + (3, 6))
    bad = np.zeros(tuple(n), bool)
    ok_node = ~np.isnan(Q[..., 0]) & S
    # cell c (index k per axis) has corners at nodes k+1, k+2 (node 0 is the margin); its 3x3x3 block of cells spans
    # nodes k .. k+3 (4 nodes, 3 edges per axis)
    for ax in range(3):
        d = np.diff(Q, axis=ax) / float(eta[ax])                  # deg/mm on each edge along ax
        jump = np.any(np.abs(np.diff(Q, axis=ax)) > JUMP_DEG, axis=-1)
        d = np.abs(d)
        d[np.isnan(d)] = np.inf
        d[jump] = np.inf
        # windows: 3 edges along ax, 4 nodes along the other two
        size = [4, 4, 4]
        size[ax] = 3
        for k0 in range(size[0]):
            for k1 in range(size[1]):
                for k2 in range(size[2]):
                    sl = d[k0:k0 + n[0], k1:k1 + n[1], k2:k2 + n[2]]
                    B[..., ax, :] = np.maximum(B[..., ax, :], sl)
    # singular: a corner of the cell ITSELF (nodes k+1, k+2; version 3, 2026-12-30 - was any node of the 3x3x3 block,
    # which closed the gripper's way up in rope_cut online). Enough: over a step the tip stays in its cell and its post
    # box's cells, and SCOTS keeps every one of those out of the bad cells. No IK / a branch jump anywhere in the
    # block still makes B infinite (below), so the cell bad.
    for k0 in (1, 2):
        for k1 in (1, 2):
            for k2 in (1, 2):
                bad |= ~ok_node[k0:k0 + n[0], k1:k1 + n[1], k2:k2 + n[2]]
    bad |= ~np.all(np.isfinite(B), axis=(-1, -2))
    B[~np.isfinite(B)] = 1e9
    flat = lambda a: a.reshape((int(np.prod(n)),) + a.shape[3:], order="F")      # noqa: E731
    return flat(B), flat(bad)


def tables(cfg, problem, log=print):
    """(B[x, axis, joint] deg/mm, bad[x], LB[x, joint] deg/mm) of a synthesis Problem's grid (cached; the joint table
    does not depend on the limits' values)."""
    from .controller import config_hash
    base = copy.deepcopy(cfg)
    base.pop("joint_limits", None)
    path = CACHE / f"{problem.arm}_{config_hash(base)}.npz"
    if path.exists():
        with np.load(path) as d:
            if int(d["version"]) == VERSION:
                return d["B"], d["bad"], d["LB"]
    Q, S, L = node_ik(cfg, problem.arm, problem.lb.astype(float), problem.eta.astype(float), problem.steps, log)
    B, bad = cell_bounds(Q, S, problem.eta.astype(float), problem.steps)
    LB = lateral_bounds(L, problem.steps, problem.rcm is not None)
    bad |= ~np.all(np.isfinite(LB), axis=1)
    LB[~np.isfinite(LB)] = 1e9
    CACHE.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, B=B.astype(np.float32), bad=bad, LB=LB.astype(np.float32), version=VERSION)
    return B.astype(np.float32), bad, LB.astype(np.float32)


def masks(cfg, problem, log=print):
    """(admissible[x, u] by the joint-speed bound, avoid[x] by IK / singularity) for a synthesis Problem (cached)."""
    v_s = speed_bound(cfg)
    # the pivot's sideways correction (rcm.lateral, its own SCOTS controller, any of its inputs, up to u_max per
    # axis) turns the joints too: its worst share is taken off each joint's budget in every cell
    lat_v = float(cfg.rcm.lateral.u_max) if problem.rcm is not None else 0.0
    B, bad, LB = tables(cfg, problem, log)
    return _admissible(B, LB, lat_v, problem.inputs().astype(float), v_s), bad, _info(B, bad, v_s, LB, lat_v)


def _admissible(B, LB, lat_v, U, v_s):
    budget = v_s - lat_v * np.asarray(LB, float)            # (cells, joints): left for the tip input
    A = np.empty((B.shape[0], len(U)), bool)
    for j, u in enumerate(np.abs(U)):
        A[:, j] = np.all(np.einsum("xij,i->xj", B, u) <= budget + 1e-9, axis=1)
    A[np.any(budget < 0, axis=1)] = False
    zero = np.all(U == 0, axis=1)
    A[:, zero] = np.all(budget >= -1e-9, axis=1)[:, None]  # (a hold: only the sideways share)
    return A


def _info(B, bad, v_s, LB, lat_v):
    return {"joint_speed_bound_deg_s": round(float(v_s), 3), "joint_bad_cells": int(bad.sum()),
            "lateral_input_max_mm_s": lat_v}

"""
SCOTS safety controller of the two arms TOGETHER, on their relative position (user 2026-12-18: "joint safety on relative
position. SCOTS certifies and chooses the moves. Only if the robots get stuck, the right of way rule steps in").

State  d = p_right - p_left                      (world mm; the two tips' relative position)
Input  v = u_right - u_left                      (mm/s; each arm's input on its own grid, so v steps by eta_u too)
Model  d+ = d + delta v + delta (w_right - w_left),   |w_i| <= w_max per arm, so the relative disturbance is 2 w_max
Safe   the two instruments' real chains (tools.gap_many: housing end, wrist, yaw joint, tip, capsules of the shaft
       radius) at least `gap_min` mm apart: tools.threshold (tool_separation_R + both tip errors) + the task's
       coop.tip_buffer. A cell is unsafe when the gap at its centre is below gap_min + half its diagonal (the gap is
       1-Lipschitz in d), so every point of a safe cell is safe.

A pair of moves (u_right, u_left) is certified at d when v = u_right - u_left is an allowed input of this controller at
the cell of d; each u must also be in its own arm's safety (and reach) controller. The planner (coop.py with
coop.pairs: scots) takes only such pairs.

Synthesis: the maximal safety fixed point, as gb_fp, through pFaces (one 3D specification: the unsafe cells as obstacle
boxes, the domain the relative workspace), checked bit for bit against numpy. The dynamics are the same in every cell,
so the numpy side computes each input's post box as a fixed index window (no ties: the window offsets are checked to be
off the cell boundaries) and "all cells of the window safe" with separable sliding minima.

Limits: the chains are those of tools.bodies (the held orientation; a pivoting shaft (rcm) turns with the tip, so its
chain is an approximation there; the plan check and the runtime shafts monitor use the real shafts). The workspace is
the task's; the grid (coop.rel_eta, default 2.5 mm) is the arms' own.
"""

import hashlib
import json
import subprocess
import time

import numpy as np

from . import tools
from .geometry import Box
from .synthesis import (CACHE, KERNEL, OUT_DIR, PFACES, VARIANT, controller_from_flags, grid_steps, pfaces_available,
                        read_raw)


class _World:
    def __init__(self, avoid):
        self.avoid, self.zones, self.free_cap = avoid, [], 1.0e6


class RelativeProblem:
    """The abstraction on d (float32, as pFaces); the same attribute names as synthesis.Problem."""

    def __init__(self, cfg, gap_min, eta=2.5):
        self.cfg, self.arm, self.gap_min = cfg, "relative", float(gap_min)
        ws = cfg.task.workspace
        lo = np.array([ws.x[0] - ws.x[1], ws.y[0] - ws.y[1], ws.z[0] - ws.z[1]], float)
        hi = -lo
        self.delta = float(cfg.timing.delta)
        self.w_max = 2.0 * float(cfg.model.w_max)                   # the two arms' disturbances, opposite in the worst case
        e = float(eta)
        self.steps = grid_steps(lo, hi, e)
        self.lb = lo.astype(np.float32)
        self.eta = np.full(3, e, np.float32)
        self.ub = (lo + (self.steps - 1) * e + e * 1e-3).astype(np.float32)
        um, eu = 2.0 * float(cfg.grid.u_max), float(cfg.grid.eta_u)
        self.ulb, self.uub = np.full(3, -um, np.float32), np.full(3, um, np.float32)
        self.ueta = np.full(3, eu, np.float32)
        self.usteps = (np.floor((self.uub - self.ulb) / self.ueta) + 1).astype(int)
        self.n_x, self.n_u = int(np.prod(self.steps)), int(np.prod(self.usteps))
        self.feasible = feasible_inputs(cfg, self.inputs())
        self.lit = "f"
        self.unsafe = self._unsafe()
        self.world = _World(self._boxes())

    def centers(self):
        k = np.stack(np.unravel_index(np.arange(self.n_x), self.steps, order="F"), axis=1)
        return (self.lb + k.astype(np.float32) * self.eta).astype(np.float32)

    def inputs(self):
        k = np.stack(np.unravel_index(np.arange(self.n_u), self.usteps, order="F"), axis=1)
        return (self.ulb + k.astype(np.float32) * self.ueta).astype(np.float32)

    def _unsafe(self):
        x = self.centers().astype(float)
        gap = np.concatenate([tools.gap_many(self.cfg, x[i:i + 20000]) for i in range(0, len(x), 20000)])
        return gap < self.gap_min + float(self.eta[0]) * np.sqrt(3.0) / 2.0

    def _boxes(self):
        """The unsafe cells as boxes: runs along x of each (y, z) row, a quarter cell around the run's centres (the
        cell-centre-in-box test then picks exactly those cells)."""
        U = self.unsafe.reshape(self.steps, order="F")
        e, q = float(self.eta[0]), float(self.eta[0]) / 4.0
        out = []
        for iz in range(self.steps[2]):
            for iy in range(self.steps[1]):
                row = U[:, iy, iz]
                if not row.any():
                    continue
                d = np.diff(np.r_[0, row.astype(np.int8), 0])
                for a, b in zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1):
                    lo = self.lb.astype(float) + np.array([a, iy, iz]) * e - q
                    hi = self.lb.astype(float) + np.array([b, iy, iz]) * e + q
                    out.append(Box(lo, hi, "tools too close"))
        return out

    # ---- pFaces files (as synthesis.Problem: no speed zones here, each arm's own controller has them)
    def zones_header(self, speed_3d=None):
        return ("// generated by nova2scots.relative: no input restrictions (each arm's own controller has its zones)\n"
                "void post_ODE(concrete_t* xx, concrete_t* rr, const concrete_t* x, const concrete_t* r, "
                "const concrete_t* u) {}\n")

    def cfg_text(self, header_path, project):
        from .synthesis import Problem
        return Problem.cfg_text(self, header_path, project).replace(
            "for the relative arm (arm base frame, mm)", "for the RELATIVE position of the two tips (d = right - left, "
            "world mm; input v = u_right - u_left)")

    # ---- the post windows (numpy side)
    def windows(self):
        """Per input axis value: (first, last) cell offset of the post box relative to the cell; asserts no ties."""
        F = np.float32
        dt, e = F(self.delta), self.eta[0]
        rr = F(e / F(2.0)) + F(self.delta * self.w_max)
        half = e / F(2.0)
        vals = (self.ulb[0] + np.arange(self.usteps[0]).astype(F) * self.ueta[0]).astype(F)
        out = []
        for v in vals:
            s = F(dt * v)
            a = (s - rr + half) / e
            b = (s + rr + half) / e
            for t in (a, b):
                if abs(float(t) - round(float(t))) < 1e-3:
                    raise ValueError(f"relative: post window edge on a cell boundary ({float(t)}): pick another eta")
            out.append((int(np.floor(a)), int(np.floor(b))))
        return out


def _shift_min(A, axis, a, b):
    """out[k] = all(A[k + a .. k + b]) along axis (False where the window leaves the grid: post outside the domain)."""
    n = A.shape[axis]
    out = np.ones_like(A)
    for o in range(a, b + 1):
        sl_src = [slice(None)] * 3
        sl_dst = [slice(None)] * 3
        if o >= 0:
            sl_dst[axis], sl_src[axis] = slice(0, n - o), slice(o, n)
            edge = [slice(None)] * 3
            edge[axis] = slice(n - o, n)
        else:
            sl_dst[axis], sl_src[axis] = slice(-o, n), slice(0, n + o)
            edge = [slice(None)] * 3
            edge[axis] = slice(0, -o)
        out[tuple(sl_dst)] &= A[tuple(sl_src)]
        out[tuple(edge)] = False
    return out


def _inside(pr):
    """inside[axis][v] (steps[axis],) bool: the post box of a cell along that axis lies in [lb, ub] (float32, exactly
    as reference_synthesis computes it)."""
    F = np.float32
    dt, e = F(pr.delta), pr.eta[0]
    rr = F(e / F(2.0)) + F(pr.delta * pr.w_max)
    vals = (pr.ulb[0] + np.arange(pr.usteps[0]).astype(F) * pr.ueta[0]).astype(F)
    out = []
    for ax in range(3):
        x = (pr.lb[ax] + np.arange(pr.steps[ax]).astype(F) * pr.eta[ax]).astype(F)
        lb, ub = pr.lb[ax], pr.ub[ax]
        row = []
        for v in vals:
            xx = (x + dt * v).astype(F)
            plo, phi = (xx - rr).astype(F), (xx + rr).astype(F)
            row.append((plo >= lb) & (plo <= ub) & (phi >= lb) & (phi <= ub))
        out.append(row)
    return out


def feasible_inputs(cfg, V):
    """(2026-12-23, 10 mm/s cap) Boolean (len(V),): the relative input v can be made by a pair of the arms' own grid
    inputs (eta_u steps, <= grid.u_max per axis) each within the 3D tip-speed cap safety.hardware_speed_cap:
    v = u_right - u_left. The fixed point uses only these, so every certified v has a pair that can be executed
    (with a box of +-2 u_max the controller had certified cells only fast diagonals over the cap could keep)."""
    um, eu = float(cfg.grid.u_max), float(cfg.grid.eta_u)
    cap = float(cfg.safety.hardware_speed_cap)
    # (2026-12-24, plan at 7.5 / 9 mm/s under the 10 mm/s cap) the relative controller is a PLANNING controller: its
    # pairs are the plan's moves, so each arm's input is also within the plan's caps (coop_defaults u_max per axis,
    # speed_3d_max in 3D). Built with the 10 mm/s cap it certified cells (tube_cut, gap 27.5 mm) only a 10 mm/s escape
    # keeps, which the plan cannot take: both arms stuck
    cd = cfg.get("coop_defaults") or {}
    um = min(um, float(cd.get("u_max", um)))
    cap = min(cap, float(cd.get("speed_3d_max", cap)))
    g = np.arange(-um, um + 1e-9, eu)
    U = np.array([(a, b, c) for a in g for b in g for c in g], float)
    U = U[np.linalg.norm(U, axis=1) <= cap + 1e-9]
    D = np.unique(np.round((U[:, None, :] - U[None, :, :]).reshape(-1, 3) / eu).astype(int), axis=0)
    have = {tuple(r) for r in D}
    k = np.round(np.asarray(V, float) / eu).astype(int)
    return np.array([tuple(r) in have for r in k], bool)


def _bcast(m, ax):
    shape = [1, 1, 1]
    shape[ax] = len(m)
    return m.reshape(shape)


def numpy_synthesis(pr, max_iter=500):
    """allowed (n_x, n_u) bool, domain (n_x,), iterations: the same fixed point as gb_fp / reference_synthesis."""
    win = pr.windows()
    ins = _inside(pr)
    nv = len(win)
    S = (~pr.unsafe).reshape(pr.steps, order="F")
    avoid = ~S.copy()

    def per_input(S):
        X = [_shift_min(S, 0, *win[i]) & _bcast(ins[0][i], 0) for i in range(nv)]
        for i in range(nv):
            XY = [_shift_min(X[i], 1, *win[j]) & _bcast(ins[1][j], 1) for j in range(nv)]
            for j in range(nv):
                for k in range(nv):
                    if not pr.feasible[i + nv * (j + nv * k)]:      # (feasible_inputs: not executable under the cap)
                        yield i, j, k, np.zeros(S.shape, bool)
                        continue
                    yield i, j, k, _shift_min(XY[j], 2, *win[k]) & _bcast(ins[2][k], 2)
    for it in range(1, max_iter + 1):
        ok = np.zeros(S.shape, bool)
        for *_, m in per_input(S):
            ok |= m
        S_new = ok & ~avoid
        if np.array_equal(S_new, S):
            break
        S = S_new
    else:
        raise RuntimeError("relative: safety fixed point did not converge")
    def columns():                                                  # (input index, allowed cells of that input)
        for i, j, k, m in per_input(S):
            yield i + nv * (j + nv * k), (m & S).reshape(-1, order="F")  # input index: dimension 0 fastest
    return columns, S.reshape(-1, order="F"), it


def numpy_synthesis_full(pr):
    """allowed (n_x, n_u) bool, domain, iterations (small problems: tests and the reference check)."""
    columns, dom, it = numpy_synthesis(pr)
    allowed = np.zeros((pr.n_u, pr.n_x), bool)
    for col, m in columns():
        allowed[col] = m
    return np.ascontiguousarray(allowed.T), dom, it


def run_pfaces(pr):
    out = OUT_DIR / "relative"
    out.mkdir(parents=True, exist_ok=True)
    header = out / "zones.h"
    header.write_text(pr.zones_header())
    project = "relative"
    (out / f"{project}.cfg").write_text(pr.cfg_text(header, project))
    raw = out / f"{project}.raw"
    raw.unlink(missing_ok=True)
    t0 = time.monotonic()
    result = subprocess.run([str(PFACES), "-G", "-d", "1", "-k", f"{VARIANT}@{KERNEL}", "-cfg", f"{project}.cfg", "-p"],
                            cwd=out, capture_output=True, text=True, timeout=3600)
    seconds = time.monotonic() - t0
    (out / "pfaces.log").write_text(result.stdout + result.stderr)
    if result.returncode != 0 or not raw.exists():
        tail = "\n".join((result.stdout + result.stderr).splitlines()[-15:])
        raise RuntimeError(f"pFaces failed for the relative specification (log {out / 'pfaces.log'}):\n{tail}")
    _, flags = read_raw(raw)
    raw.unlink()
    if flags.shape != (pr.n_x, pr.n_u):
        raise RuntimeError(f"relative: pFaces gave {flags.shape}, expected {(pr.n_x, pr.n_u)}")
    allowed = np.empty(flags.shape, bool)                       # = controller_from_flags, in row blocks (memory)
    for i in range(0, len(flags), 200000):
        allowed[i:i + 200000] = controller_from_flags(flags[i:i + 200000])[0]
    del flags
    return allowed, seconds


class RelativeController:
    def __init__(self, lb, eta, steps, ulb, ueta, usteps, bits, meta):
        self.lb, self.eta, self.steps = np.asarray(lb, float), np.asarray(eta, float), np.asarray(steps, int)
        self.ulb, self.ueta, self.usteps = np.asarray(ulb, float), np.asarray(ueta, float), np.asarray(usteps, int)
        self.bits, self.meta = bits, meta
        self.n_u = int(np.prod(self.usteps))

    def cell(self, d):
        k = np.floor((np.asarray(d, float) - self.lb) / self.eta + 0.5).astype(int)
        if np.any(k < 0) or np.any(k >= self.steps):
            return None
        return int(k[0] + self.steps[0] * (k[1] + self.steps[1] * k[2]))

    def allowed_at(self, d):
        """Boolean (n_u,) of the allowed relative inputs at the cell of d (all False outside the grid)."""
        c = self.cell(d)
        if c is None:
            return np.zeros(self.n_u, bool)
        return np.unpackbits(self.bits[c], count=self.n_u).astype(bool)

    def in_domain(self, d):
        return bool(self.allowed_at(d).any())

    def pairs_ok(self, d, U_right, U_left):
        """Boolean (len(U_right), len(U_left)): is the pair certified at d."""
        m = self.allowed_at(d)
        V = np.asarray(U_right, float).reshape(-1, 3)[:, None, :] - np.asarray(U_left, float).reshape(-1, 3)[None, :, :]
        k = np.rint((V - self.ulb) / self.ueta).astype(int)
        inside = np.all((k >= 0) & (k < self.usteps), axis=2)
        k = np.clip(k, 0, self.usteps - 1)
        idx = k[..., 0] + self.usteps[0] * (k[..., 1] + self.usteps[1] * k[..., 2])
        return inside & m[idx]


def _key(cfg, gap_min, eta):
    blob = json.dumps([5, gap_min, eta, cfg["task"]["workspace"], cfg["timing"]["delta"], cfg["model"]["w_max"],
                       cfg["safety"]["hardware_speed_cap"],
                       (cfg.get("coop_defaults") or {}).get("u_max"), (cfg.get("coop_defaults") or {}).get("speed_3d_max"),
                       cfg["grid"]["u_max"], cfg["grid"]["eta_u"], cfg["arms"], cfg["instrument"], cfg["robots"],
                       cfg["monitors"].get("tool_separation_R"), cfg["monitors"].get("tool_tip_error"),
                       (cfg.get("rcm") or {}), cfg["errors"]], sort_keys=True, default=str)
    return hashlib.sha1(blob.encode()).hexdigest()[:12]


def load_or_synthesize(cfg, gap_min, eta=2.5, backend="auto", log=print):
    """The relative controller (cached in results/cache/controllers/relative_<hash>.npz)."""
    h = _key(cfg, float(gap_min), float(eta))
    path = CACHE / "controllers" / f"relative_{h}.npz"
    if path.exists():
        z = np.load(path, allow_pickle=True)
        return RelativeController(z["lb"], z["eta"], z["steps"], z["ulb"], z["ueta"], z["usteps"], z["bits"],
                                  z["meta"].item())
    pr = RelativeProblem(cfg, gap_min, eta)
    log(f"  relative (both arms): safety controller on d = right - left ({pr.n_x} cells x {pr.n_u} inputs, "
        f"{len(pr.world.avoid)} obstacle boxes, tools >= {gap_min:.1f} mm apart) ...")
    t0 = time.monotonic()
    columns, dom, it = numpy_synthesis(pr)
    meta = {"numpy_iterations": it, "gap_min": float(gap_min), "eta": float(eta), "domain_cells": int(dom.sum()),
            "cells": pr.n_x, "unsafe_cells": int(pr.unsafe.sum())}
    if backend == "auto":
        backend = "pfaces" if pfaces_available() else "numpy"
    if not pr.feasible.all():   # (feasible_inputs) the pFaces spec has no input mask: the same fixed point in numpy
        backend = "numpy"
        meta["feasible_inputs"] = int(pr.feasible.sum())
    if backend == "pfaces":
        allowed, seconds = run_pfaces(pr)
        diff = 0
        t1 = time.monotonic()
        for col, m in columns():                                    # numpy, one input at a time, against pFaces
            diff += int(np.count_nonzero(allowed[:, col] != m))
        meta.update(pfaces_seconds=round(seconds, 1), numpy_seconds=round(time.monotonic() - t1, 1),
                    pfaces_equals_numpy=diff == 0)
        if diff:
            raise RuntimeError(f"relative: pFaces and numpy controllers differ ({diff} pairs)")
        bits = np.packbits(allowed, axis=1)
        del allowed
    else:
        allowed = np.zeros((pr.n_u, pr.n_x), bool)                 # (the fixed point above, not run again)
        for col, m in columns():
            allowed[col] = m
        bits = np.packbits(np.ascontiguousarray(allowed.T), axis=1)
        del allowed
        meta["numpy_seconds"] = round(time.monotonic() - t0, 1)
    meta["backend"] = backend
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, lb=pr.lb, eta=pr.eta, steps=pr.steps, ulb=pr.ulb, ueta=pr.ueta, usteps=pr.usteps,
                        bits=bits, meta=np.array(meta, dtype=object))
    log(f"  relative: {meta['domain_cells']} of {pr.n_x} cells certified ({backend}"
        f"{', pFaces = numpy' if backend == 'pfaces' else ''})")
    return RelativeController(pr.lb, pr.eta, pr.steps, pr.ulb, pr.ueta, pr.usteps, bits, meta)

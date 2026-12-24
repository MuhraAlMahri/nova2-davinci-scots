"""
JOINT reach of both arms as SCOTS controllers on the MIDDLE and the GAP of the two tips (user 2026-12-24: "both their
targets should be in the specs file and the relative safety distance between them should also be in the specs file";
the arms collaborate, they do not treat each other as obstacles; leader / follower only when they get stuck).

Coordinates (exact, nothing lost):   c = (p_left + p_right) / 2      (middle)
                                     d =  p_right - p_left           (gap)
Inputs                               u_c = (u_left + u_right) / 2,   u_d = u_right - u_left
Model (nominal)                      c+ = c + T u_c,   d+ = d + T u_d   (independent: the joint problem splits exactly)

Both arms at their targets g_left, g_right  <=>  c at c* = (g_left + g_right) / 2  and  d at d* = g_right - g_left.

  middle controller  state c (the tip workspace box), reach c*
  gap controller     state d (the relative grid of relative.py), reach d* while staying in the RELATIVE SAFETY
                     controller's certified domain (the tools >= gap_min apart, robust, relative.py)

Each is a SCOTS reach controller (nominal model, the post of a cell = the cell box moved by T u, every cell it touches;
the fixed point W_k = W_{k-1} + {x : some u has its whole post in W_{k-1}}). Its value, the iteration a cell is won at,
is SCOTS's steps-to-go: the moves SCOTS allows at x are those whose post has a lower value.

Every planning step (0.1 s) both arms read the SAME two controllers at the current (c, d) and take ONE joint move
(u_left, u_right) = (u_c - u_d / 2, u_c + u_d / 2): of the joint moves every SCOTS safety controller certifies (each
arm's own, the relative one at the 0.1 s step) and the task allows (speed caps, cut lines, holds), the one with the
fewest steps-to-go of the pair (max of the two values, then their sum), ties: the smoother, then the slower.

T (coop.joint_T, 0.7 s) is the reach step: at 0.1 s a tip moves <= 1 mm, inside its 2.5 mm cell, so no 0.1 s post
leaves its cell and no reach controller is won (see params coop.reach); 0.7 s puts no post edge on a cell boundary for
these input grids. The reach is NOMINAL (as the Franka reach specs, growth 0): the robustness comes from the safety
controllers, which every move must be in. The move is chosen again every 0.1 s from the cell the tips are in.
"""

import time

import numpy as np

INF = np.int16(30000)


def _windows(vals, T, eta):
    """Per input value: (first, last) cell offset of the post of a cell (its box moved by T v)."""
    out = []
    for v in vals:
        t = T * float(v) / float(eta)
        if abs(t - round(t)) < 1e-6:
            if abs(t) > 1e-9:
                raise ValueError(f"joint: post edge on a cell boundary (T {T}, v {v}, eta {eta})")
            out.append((0, 0))
        else:
            f = int(np.floor(t))
            out.append((f, f + 1))
    return out


def _shift(A, axis, o, fill):
    """out[k] = A[k + o] along axis (fill where k + o leaves the grid)."""
    if o == 0:
        return A
    out = np.full_like(A, fill)
    n = A.shape[axis]
    src = [slice(None)] * 3
    dst = [slice(None)] * 3
    if o > 0:
        src[axis], dst[axis] = slice(o, n), slice(0, n - o)
    else:
        src[axis], dst[axis] = slice(0, n + o), slice(-o, n)
    out[tuple(dst)] = A[tuple(src)]
    return out


def reach_levels(steps, target, avoid, wins, max_iter=2000):
    """SCOTS reach fixed point with values. steps (3,), target / avoid (3D bool, 'F' cell order as pFaces is only the
    flattening; here plain 3D arrays indexed [i, j, k]), wins: per axis the list of input windows. Returns int16 L:
    the iteration a cell is won at (0 = target), INF never."""
    L = np.full(tuple(steps), INF, np.int16)
    L[target & ~avoid] = 0
    kinds = []
    for ax in range(3):
        one = sorted({w[0] for w in wins[ax] if w[0] == w[1]})
        two = sorted({w[0] for w in wins[ax] if w[1] == w[0] + 1})
        kinds.append((one, two))
    it = 0
    for it in range(1, max_iter + 1):
        best = np.full_like(L, INF)
        for k0 in (0, 1):
            for k1 in (0, 1):
                for k2 in (0, 1):
                    offs = [kinds[ax][k] for ax, k in enumerate((k0, k1, k2))]
                    if not all(offs):
                        continue
                    M = L
                    for ax, k in enumerate((k0, k1, k2)):       # max over the window (1 or 2 cells) per axis
                        if k:
                            M = np.maximum(M, _shift(M, ax, 1, INF))
                    for ax in range(3):                         # min over the windows' offsets (a product: separable)
                        R = np.full_like(M, INF)
                        for o in offs[ax]:
                            np.minimum(R, _shift(M, ax, o, INF), out=R)
                        M = R
                    np.minimum(best, M, out=best)
        new = np.where(best < INF, best + 1, INF).astype(np.int16)
        new = np.minimum(L, new)
        new[avoid] = INF
        if np.array_equal(new, L):
            break
        L = new
    return L, it


class ReachGrid:
    """One reach controller (middle or gap): grid, input values per axis, windows, and the values per target."""

    def __init__(self, name, lb, eta, steps, vals, T, avoid=None, keep=6, half=1):
        self.name, self.half = name, int(half)
        self.lb, self.eta, self.steps = np.asarray(lb, float), float(eta), np.asarray(steps, int)
        self.vals, self.T = np.asarray(vals, float), float(T)
        self.win = _windows(self.vals, self.T, self.eta)
        self.avoid = np.zeros(tuple(self.steps), bool) if avoid is None else avoid
        self.cache, self.keep = {}, int(keep)
        self.seconds, self.syntheses = 0.0, 0

    def cell(self, x):
        k = np.floor((np.asarray(x, float) - self.lb) / self.eta + 0.5).astype(int)
        return None if (np.any(k < 0) or np.any(k >= self.steps)) else tuple(int(v) for v in k)

    def levels(self, goal):
        k = self.cell(goal)
        if k is None:
            raise RuntimeError(f"joint {self.name}: target {np.round(goal, 2).tolist()} outside the grid")
        if k in self.cache:
            self.cache[k] = self.cache.pop(k)
            return self.cache[k]
        # the target: the cells within `half` cells of the goal's (a post covers two cells per moving axis, so a
        # one-cell target is never won; the last mm are the terminal approach, JointReach.terminal)
        tgt = np.zeros(tuple(self.steps), bool)
        h = self.half
        tgt[tuple(slice(max(0, k[ax] - h), k[ax] + h + 1) for ax in range(3))] = True
        if not (tgt & ~self.avoid).any():       # target not in the certified domain: the nearest certified cells
            idx = np.argwhere(~self.avoid)
            dist = np.abs(idx - np.array(k)).max(1)
            near = idx[dist == dist.min()]
            tgt[tuple(near.T)] = True
        t0 = time.monotonic()
        L, it = reach_levels(self.steps, tgt, self.avoid, [self.win] * 3)
        self.seconds += time.monotonic() - t0
        self.syntheses += 1
        self.cache[k] = L
        while len(self.cache) > self.keep:
            self.cache.pop(next(iter(self.cache)))
        return L

    def value(self, goal, x, U):
        """SCOTS steps-to-go of where each input of U (n, 3) takes the tip in one reach step T from x (nominal model),
        interpolated between the cell centres (trilinear; INF where a corner is not won or outside the grid).
        (2026-12-24: the largest value over the post of x's CELL, and then the value of the one cell x + T u lies in,
        tied standing still with every slow move inside a 2.5 mm cell: the knife stood still on its straight leg in
        rope_cut, the ties going to the slowest move)"""
        L = self.levels(goal)
        X = (np.asarray(x, float)[None, :] + self.T * np.asarray(U, float) - self.lb) / self.eta
        k0 = np.floor(X).astype(int)
        f = X - k0
        out = np.zeros(len(U))
        bad = np.zeros(len(U), bool)
        for a in (0, 1):
            for b in (0, 1):
                for c in (0, 1):
                    k = k0 + np.array([a, b, c])
                    ok = np.all((k >= 0) & (k < self.steps), axis=1)
                    v = np.full(len(U), float(INF))
                    v[ok] = L[k[ok, 0], k[ok, 1], k[ok, 2]]
                    w = (f[:, 0] if a else 1 - f[:, 0]) * (f[:, 1] if b else 1 - f[:, 1]) * (f[:, 2] if c else 1 - f[:, 2])
                    bad |= (v >= INF) & (w > 1e-9)
                    out += w * np.where(v >= INF, 0.0, v)
        out[bad] = float(INF)
        return out

    def here(self, goal, x):
        k = self.cell(x)
        return int(INF) if k is None else int(self.levels(goal)[k])


class JointReach:
    """The middle and gap reach controllers of both arms (one joint specification), on the relative controller's grid."""

    def __init__(self, cfg, rel, P_ctrls, offsets, T=0.7, log=print):
        self.cfg, self.rel, self.T, self.off = cfg, rel, float(T), offsets
        um, eu = float(cfg.grid.u_max), float(cfg.grid.eta_u)
        n = int(round(um / eu))
        # each arm's own inputs are k eta_u, |.| <= u_max per axis: u_c in steps of eta_u / 2 up to u_max,
        # u_d in steps of eta_u up to 2 u_max
        vals_c = np.arange(-2 * n, 2 * n + 1) * eu / 2.0
        vals_c = vals_c[np.abs(vals_c) <= um + 1e-9]
        vals_d = np.arange(-2 * n, 2 * n + 1) * eu
        ws = cfg.task.workspace
        lo = np.array([ws.x[0], ws.y[0], ws.z[0]], float)
        hi = np.array([ws.x[1], ws.y[1], ws.z[1]], float)
        e = float(rel.eta[0])
        steps_c = (np.floor((hi - lo) / e + 1e-9).astype(int) + 1)
        self.mid = ReachGrid("middle", lo, e, steps_c, vals_c, self.T)
        dom = np.zeros(len(rel.bits), bool)
        for i in range(0, len(rel.bits), 200000):
            dom[i:i + 200000] = rel.bits[i:i + 200000].any(axis=1)
        avoid = ~dom.reshape(tuple(rel.steps), order="F")
        self.gap = ReachGrid("gap", rel.lb, e, rel.steps, vals_d, self.T, avoid=avoid)
        # each arm's OWN reach controller (its target, avoiding what its own safety controller does not certify: its
        # keep-outs and reach limits), on its safety controller's grid in its base frame: the middle and the gap do not
        # see one arm's keep-outs (rope_cut: the joint reach drove the gripper up into its reach limit and stopped)
        self.own = {}
        for a, ctrl in P_ctrls.items():
            av = ~ctrl.domain.reshape(tuple(ctrl.steps), order="F")
            self.own[a] = ReachGrid(a, ctrl.lb, float(ctrl.eta[0]), ctrl.steps, vals_d[np.abs(vals_d) <= um + 1e-9],
                                    self.T, avoid=av)
        self.log = log
        self.use_middle = False
        self.stats = {"steps": 0, "no_joint_move": 0, "reach_moves": 0, "not_won": 0, "terminal": 0, "ik_refused": 0}
        log(f"  joint: middle grid {tuple(steps_c)} ({len(vals_c)} values per axis), gap grid {tuple(rel.steps)} "
            f"({len(vals_d)} values per axis, {int(dom.sum())} cells in the relative safety domain), T {self.T} s")

    def costs(self, goals, p, Ur, Ul):
        """(max, sum) of the two steps-to-go for every joint move (Ur[i], Ul[j]): arrays (nR, nL)."""
        cs = (goals["left"] + goals["right"]) / 2.0
        ds = goals["right"] - goals["left"]
        c = (p["left"] + p["right"]) / 2.0
        d = p["right"] - p["left"]
        D = (Ur[:, None, :] - Ul[None, :, :]).reshape(-1, 3)
        C = ((Ur[:, None, :] + Ul[None, :, :]) / 2.0).reshape(-1, 3)
        uD, iD = np.unique(np.round(D, 6), axis=0, return_inverse=True)
        uC, iC = np.unique(np.round(C, 6), axis=0, return_inverse=True)
        vd = self.gap.value(ds, d, uD)[iD.ravel()].reshape(len(Ur), len(Ul))
        vc = self.mid.value(cs, c, uC)[iC.ravel()].reshape(len(Ur), len(Ul))
        vr = self.own["right"].value(goals["right"] + self.off["right"], p["right"] + self.off["right"], Ur)[:, None]
        vl = self.own["left"].value(goals["left"] + self.off["left"], p["left"] + self.off["left"], Ul)[None, :]
        here = (self.gap.here(ds, d), self.mid.here(cs, c),
                self.own["right"].here(goals["right"] + self.off["right"], p["right"] + self.off["right"]),
                self.own["left"].here(goals["left"] + self.off["left"], p["left"] + self.off["left"]))
        terms = [vd, vr, vl] + ([vc] if self.use_middle else [])
        mx = np.maximum.reduce([np.broadcast_to(t, vd.shape) for t in terms])
        return mx, sum(np.broadcast_to(t, vd.shape) for t in terms), here

    # ------------------------------------------------------------------ the joint move of one planning step
    def arm_moves(self, P, a, p, target, wp, hold_only):
        """Arm a's moves its OWN SCOTS safety controller certifies at its tip, within what the task allows (its target
        point's speed, the 3D cap, a cut line, the blade plane, no uncut wax, trailing the blade). No ranking."""
        from .coop import OTHER, _seg_point
        c, dt = P.c, P.dt
        safe = P.ctrl[a].safe_inputs(p[a] + P.off[a])
        if not len(safe):
            raise RuntimeError(f"joint: the {a} tip {p[a].tolist()} is outside its certified domain")
        zero = np.all(np.abs(safe) < 1e-9, axis=1)
        if hold_only:
            return safe[zero] if zero.any() else safe
        cap = float(wp.step / dt if wp is not None else c.u_max)
        keep = np.all(np.abs(safe) <= cap + 1e-9, axis=1) & (np.linalg.norm(safe, axis=1) <= float(c.speed_3d_max) + 1e-9)
        if getattr(c, "planar", False):
            keep &= np.abs(safe[:, 2]) < 1e-9
        nxt = p[a] + dt * safe
        if wp is not None and wp.straight and np.allclose(target, wp.p):
            if _seg_point(P.R[a].seg_from, wp.p, p[a]) <= 1.01:           # on its cut line: stays on it
                keep &= np.array([_seg_point(P.R[a].seg_from, wp.p, x) for x in nxt]) <= 1.01
        n = P.blade_n[a]
        if n is not None:                                                  # a blade in the sponge: within its plane
            touch = P.in_sponge(p[a])[0] | P.in_sponge(nxt)
            ref = P.anchor[a] if P.anchor[a] is not None else p[a]
            keep &= ~touch | (np.abs((nxt - ref) @ n) <= P.blade_tol + 1e-9)
        if P.wax is not None and not P.wax_hit(a, p[a])[0]:
            keep &= ~P.wax_hit(a, nxt)                                     # not into the uncut wax
        lim = P.trail_limit(a, p)
        if lim is not None:                                                # never ahead of the blade along the cut
            t_ = np.asarray(P.R[a].wp.trail[0], float)
            keep &= (nxt @ t_ <= max(float(p[a] @ t_), lim) + 0.5) | zero
        du = float(getattr(c, "du_max", 0) or 0)
        if du > 0:                          # (as the planner: only while something smooth is left)
            smooth = np.all(np.abs(safe - P.u_prev[a]) <= du + 1e-9, axis=1)
            if (keep & smooth).any():
                keep &= smooth
        out = safe[keep]
        if not len(out):
            return safe[zero] if zero.any() else safe[:0]
        return out

    def step(self, P, p, q, s, targets, waiting):
        """The joint move {arm: (u, p_next, q_next, shaft_next)} of both arms, or None (no certified joint move)."""
        from .coop import ARMS
        dt = P.dt
        self.stats["steps"] += 1
        goals = {a: np.asarray(targets[a], float) for a in ARMS}
        U = {a: self.arm_moves(P, a, p, goals[a], None if P.R[a].done else P.R[a].wp, waiting[a]) for a in ARMS}
        if any(not len(U[a]) for a in ARMS):
            self.stats["no_joint_move"] += 1
            return None
        here = self.costs(goals, p, np.zeros((1, 3)), np.zeros((1, 3)))[2]
        here = here[:1] + here[2:] + (here[1:2] if self.use_middle else ())
        for a in ARMS:      # terminal approach: in the target boxes (or within one cell of its point) each arm goes
            err = goals[a] - p[a]       # straight for its exact point (the reach controllers' target is a box)
            if not waiting[a] and (max(here) == 0 or np.abs(err).max() <= 1.5 * float(self.rel.eta[0])) \
                    and np.abs(err).max() > 1e-9:
                e = np.abs(goals[a] - (p[a] + dt * U[a])).max(axis=1)
                U[a] = U[a][e <= e.min() + 1e-9]
                self.stats["terminal"] += 1
        Ur, Ul = U["right"], U["left"]
        ok = self.rel.pairs_ok(p["right"] - p["left"], Ur, Ul)
        if not ok.any():
            self.stats["no_joint_move"] += 1
            return None
        mx, sm, _ = self.costs(goals, p, Ur, Ul)
        if max(here) >= int(INF):
            self.stats["not_won"] += 1
        smooth = (np.abs(Ur - P.u_prev["right"]).sum(1)[:, None] + np.abs(Ul - P.u_prev["left"]).sum(1)[None, :])
        effort = np.linalg.norm(Ur, axis=1)[:, None] + np.linalg.norm(Ul, axis=1)[None, :]
        key = np.where(ok, mx.astype(float) * 1e6 + sm * 1e3 + smooth * 1e-1 + effort * 1e-3, np.inf)
        for _ in range(50):
            i = int(np.argmin(key))
            if not np.isfinite(key.flat[i]):
                break
            ir, il = np.unravel_index(i, key.shape)
            out = {}
            for a, u in (("right", Ur[ir]), ("left", Ul[il])):
                pn = np.round(p[a] + dt * u, 6)
                if np.all(np.abs(u) < 1e-9):
                    qn = q[a]
                else:
                    qn = P.arm[a].ik(pn + P.off[a], q[a])
                    if qn is None or not P.arm[a].singularity_ok(qn):
                        out = None
                        break
                out[a] = (u.copy(), pn, qn, P.shaft(a, qn))
            if out is not None:
                if mx[ir, il] < max(here):
                    self.stats["reach_moves"] += 1
                return out
            self.stats["ik_refused"] += 1
            key[ir, il] = np.inf
        self.stats["no_joint_move"] += 1
        return None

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
leaves its cell and no reach controller is won (see params coop.reach). The disturbance (coop.joint_w, mm/s per arm;
0 = nominal, as the Franka reach specs): each post grown by w T (the gap's by 2 w T), SCOTS's robust reach. The move
is chosen again every 0.1 s from the cell the tips are in (online: the measured tips).
"""

import time

import numpy as np

INF = np.int16(30000)


def _windows(vals, T, eta, grow=0.0):
    """Per input value: (first, last) cell offset of the post of a cell: its box moved by T v and grown by `grow` (mm,
    the disturbance over the reach step, w T) on every side (SCOTS: x+ in x + T u + [-w T, w T]). A post that only
    touches a cell at its boundary does not cover it."""
    out = []
    g = float(grow) / float(eta)
    for v in vals:
        t = T * float(v) / float(eta)
        lo, hi = t - 0.5 - g, t + 0.5 + g
        out.append((int(np.ceil(lo - 0.5 + 1e-6)), int(np.floor(hi + 0.5 - 1e-6))))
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


def reach_levels(steps, target, avoid, wins, max_iter=2000, boxes=None):
    """SCOTS reach fixed point with values. steps (3,), target / avoid (3D bool, 'F' cell order as pFaces is only the
    flattening; here plain 3D arrays indexed [i, j, k]), wins: per axis the list of input windows. Returns int16 L:
    the iteration a cell is won at (0 = target), INF never. boxes: instead of the one product input set (wins), a
    UNION of product sets, each [wins axis 0, wins axis 1, wins axis 2]: the inputs under a 3D speed cap (see
    cap_boxes); each box's step is separable, the union is the min over the boxes."""
    L = np.full(tuple(steps), INF, np.int16)
    L[target & ~avoid] = 0
    sets = []
    for w3 in (boxes if boxes is not None else [wins]):
        kinds = []                              # per axis: {window width: [first offsets]}
        for ax in range(3):
            by = {}
            for f, l in w3[ax]:
                by.setdefault(l - f + 1, set()).add(f)
            kinds.append({w: sorted(o) for w, o in by.items()})
        sets.append((kinds, [(w0, w1, w2) for w0 in kinds[0] for w1 in kinds[1] for w2 in kinds[2]]))
    it = 0
    for it in range(1, max_iter + 1):
        best = np.full_like(L, INF)
        for kinds, ws in ((k_, c_) for k_, cs in sets for c_ in cs):
            M = L
            for ax, w in enumerate(ws):                 # max over the post (w cells per axis; separable)
                if w > 1:
                    R = M.copy()
                    for j in range(1, w):
                        np.maximum(R, _shift(M, ax, j, INF), out=R)
                    M = R
            for ax, w in enumerate(ws):                 # min over the inputs' offsets (a product: separable)
                R = np.full_like(M, INF)
                for o in kinds[ax][w]:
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


def cap_boxes(vals, cap3):
    """Per-axis caps (a0, a1, a2) of the largest product sets {|u_i| <= a_i} of the input values `vals` (per axis)
    inside the 3D speed cap |u| <= cap3: their union is every input of the grid under the cap (2026-12-31, tube_cut:
    a table built from the product of +-7.5 mm/s per axis, up to 13 mm/s in 3D, won the gripper's cell only with moves
    over the 10 mm/s tip cap and ranked every move under it below standing: the planner stood, the run stopped)."""
    import itertools
    a = sorted({abs(float(v)) for v in vals})
    pts = [c for c in itertools.product(a, repeat=3) if np.linalg.norm(c) <= cap3 + 1e-9]
    top = [c for c in pts if not any(d != c and all(d[i] >= c[i] for i in range(3)) for d in pts)]
    return sorted(set(top))


def _unique_rows(X):
    """np.unique(np.round(X, 6), axis=0, return_inverse=True) for (n, 3) moves, without the row sort (2026-12-30,
    online wax_layers: the two row uniques were half of a ~20 ms planning step, so steps went over the 20 ms tick):
    each row as one int64 key (its components in micrometres), a 1-D unique of the keys. The same rows (in the same
    order: the keys sort as the rows do lexicographically) and the same inverse."""
    k = np.rint(np.asarray(X, float) * 1e6).astype(np.int64)        # 1e-6 mm, as the round to 6 decimals
    lo = k.min(axis=0)
    k = k - lo
    span = k.max(axis=0) + 1
    key = (k[:, 0] * span[1] + k[:, 1]) * span[2] + k[:, 2]
    u, first, inv = np.unique(key, return_index=True, return_inverse=True)
    return (k[first] + lo).astype(float) / 1e6, inv.ravel()


class ReachGrid:
    """One reach controller (middle or gap): grid, input values per axis, windows, and the values per target."""

    def __init__(self, name, lb, eta, steps, vals, T, avoid=None, keep=6, half=1, grow=0.0, cap3=None):
        self.name, self.half, self.grow = name, int(half), float(grow)
        self.lb, self.eta, self.steps = np.asarray(lb, float), float(eta), np.asarray(steps, int)
        self.vals, self.T = np.asarray(vals, float), float(T)
        self.win = _windows(self.vals, self.T, self.eta, self.grow)
        # (cap3, mm/s: the inputs are those under a 3D speed cap, a union of product sets, cap_boxes)
        self.boxes = None if cap3 is None else [
            [_windows(self.vals[np.abs(self.vals) <= c[ax] + 1e-9], self.T, self.eta, self.grow) for ax in range(3)]
            for c in cap_boxes(self.vals, float(cap3))]
        self.avoid = np.zeros(tuple(self.steps), bool) if avoid is None else avoid
        self.cache, self.keep = {}, int(keep)
        self.seconds, self.syntheses = 0.0, 0
        self.frozen, self.late = False, []      # (online: after startup every table should be there already)
        self.alias = {}                         # (online: a target cell served by its neighbour's table)

    def cell(self, x):
        k = np.floor((np.asarray(x, float) - self.lb) / self.eta + 0.5).astype(int)
        return None if (np.any(k < 0) or np.any(k >= self.steps)) else tuple(int(v) for v in k)

    def built(self, goal, extra=None):
        """Online (frozen): is the table for this target in memory (its own, or a neighbour's that levels() would
        reuse), so that levels() builds nothing."""
        k = self.cell(goal)
        if k is None:
            return False
        key = k if extra is None else (k, extra[0])
        if key in self.cache:
            return True
        return any(c not in self.alias and (len(c) == 2) == (extra is not None) and (extra is None or c[1] == extra[0])
                   and max(abs(a_ - b_) for a_, b_ in zip(c if extra is None else c[0], k)) <= self.half
                   for c in self.cache)

    def levels(self, goal, extra=None):
        """extra (name, mask): more cells to avoid for this table (e.g. the wax not yet cut, coop.free_cut)."""
        k = self.cell(goal)
        if k is None:
            raise RuntimeError(f"joint {self.name}: target {np.round(goal, 2).tolist()} outside the grid")
        key = k if extra is None else (k, extra[0])
        avoid = self.avoid if extra is None else (self.avoid | extra[1])
        if key in self.cache:
            self.cache[key] = self.cache.pop(key)
            return self.cache[key]
        if self.frozen:
            # (online, 2026-12-26: 2 - 11 s pauses for tables built in the run) an arm that stops a cell beside where
            # the startup run had it: the table of that neighbouring target, whose target box (+-half cells, half >=
            # 1) holds this cell too. Only tables built for their own cell (no chains)
            near = [c for c in self.cache if c not in self.alias and (len(c) == 2) == (extra is not None) and
                    (extra is None or c[1] == extra[0]) and
                    max(abs(a_ - b_) for a_, b_ in zip(c if extra is None else c[0], k)) <= self.half]
            if near:
                c = min(near, key=lambda c: sum(abs(a_ - b_) for a_, b_ in zip(c if extra is None else c[0], k)))
                self.alias[key] = c
                self.cache[key] = self.cache[c]
                return self.cache[key]
        # the target: the cells within `half` cells of the goal's (a post covers two cells per moving axis, so a
        # one-cell target is never won; the last mm are the terminal approach, JointReach.terminal)
        tgt = np.zeros(tuple(self.steps), bool)
        h = self.half
        tgt[tuple(slice(max(0, k[ax] - h), k[ax] + h + 1) for ax in range(3))] = True
        if not (tgt & ~avoid).any():       # target not in the certified domain: the nearest certified cells
            idx = np.argwhere(~avoid)
            dist = np.abs(idx - np.array(k)).max(1)
            r = int(dist.min())                 # (the nearest certified cells, at least a few dozen: one or two
            while (dist <= r).sum() < 64:       # alone may lie in a pocket nothing reaches)
                r += 1
            near = idx[dist <= r]
            tgt[tuple(near.T)] = True
        t0 = time.monotonic()
        L, it = reach_levels(self.steps, tgt, avoid, [self.win] * 3, boxes=self.boxes)
        self.seconds += time.monotonic() - t0
        self.syntheses += 1
        if self.frozen:                         # (online: a table not built at startup, built now: a slow step)
            self.late.append((key, round(time.monotonic() - t0, 2)))
        self.cache[key] = L
        while self.keep and len(self.cache) > self.keep:
            self.cache.pop(next(iter(self.cache)))
        return L

    def value(self, goal, x, U, extra=None):
        """SCOTS steps-to-go of where each input of U (n, 3) takes the tip in one reach step T from x (nominal model),
        interpolated between the cell centres (trilinear; INF where a corner is not won or outside the grid).
        (2026-12-24: the largest value over the post of x's CELL, and then the value of the one cell x + T u lies in,
        tied standing still with every slow move inside a 2.5 mm cell: the knife stood still on its straight leg in
        rope_cut, the ties going to the slowest move)"""
        L = self.levels(goal, extra)
        X = (np.asarray(x, float)[None, :] + self.T * np.asarray(U, float) - self.lb) / self.eta
        # (2026-12-31, tube_cut_free_end: a post exactly on a cell plane came out at 8.0000003 cells (float noise in
        # the grid's lb), a 3e-7 weight on the masked cell above it made every upward move INF and the knife stood
        # 0.75 mm under its under-cut start: snapped to 1e-6 cell)
        X = np.round(X, 6)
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

    def post_value(self, goal, x, U, extra=None):
        """SCOTS's own rule: per input of U, the largest value over the POST of x's cell (its box moved by T u, grown
        by the disturbance; every cell it touches, as the table was built). A move with a value below the cell's
        is one the reach controller allows there. (value() interpolates at x + T u: near a corner of the winning set
        that mixes in a cell the post does not touch, and every move under the speed cap ranked at or above
        standing: tube_cut 2026-12-31, the gripper over the waiting knife.)"""
        L = self.levels(goal, extra)
        k = self.cell(x)
        out = np.full(len(U), float(INF))
        if k is None:
            return out
        k = np.array(k)
        g = float(self.grow) / float(self.eta)
        t = self.T * np.asarray(U, float) / float(self.eta)
        lo = np.ceil(t - 1.0 - g + 1e-6).astype(int) + k
        hi = np.floor(t + 1.0 + g - 1e-6).astype(int) + k
        ok = np.all((lo >= 0) & (hi < self.steps), axis=1)
        for i in np.where(ok)[0]:
            out[i] = float(L[lo[i, 0]:hi[i, 0] + 1, lo[i, 1]:hi[i, 1] + 1, lo[i, 2]:hi[i, 2] + 1].max())
        return out

    def here(self, goal, x, extra=None):
        k = self.cell(x)
        return int(INF) if k is None else int(self.levels(goal, extra)[k])


class JointReach:
    """The middle and gap reach controllers of both arms (one joint specification), on the relative controller's grid."""

    def __init__(self, cfg, rel, P_ctrls, offsets, T=0.7, log=print, w=0.0, half=1, gap_half=None, w_own=None,
                 own_half=None):
        self.cfg, self.rel, self.T, self.off = cfg, rel, float(T), offsets
        # the disturbance (SCOTS, robust reach): each tip p+ = p + T u + T w, |w| <= w_max per axis (model.w_max, the
        # safety controllers' bound); the middle moves by T w too, the gap by 2 T w (both arms' errors, as relative.py)
        self.w = float(w or 0.0)        # (0: nominal, as the Franka reach specs, growth 0)
        self.half = int(half)
        # the gap's target rectangle (as the Franka specs': half-width 1.4 cells = +-2 cells; with +-1 a standing
        # arm's measured spot put the box in a pocket of the one-arm-standing domain, tube_cut online)
        self.gap_half = int(gap_half or half)
        g1, g2 = self.w * self.T, 2.0 * self.w * self.T
        kw1, kw2 = dict(half=self.half, grow=g1), dict(half=self.gap_half, grow=g2)
        # (2026-12-26, user: the disturbance, SCOTS's own way, so a tip's tracking error does not put it in a
        # keep-out) each arm's OWN table alone with its disturbance w_own (the gap's tables win nothing with one)
        self.w_own = self.w if w_own is None else float(w_own)
        self.own_half = self.half if own_half is None else int(own_half)
        kwo = dict(half=self.own_half, grow=self.w_own * self.T)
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
        self.mid = ReachGrid("middle", lo, e, steps_c, vals_c, self.T, **kw1)
        dom = np.zeros(len(rel.bits), bool)
        for i in range(0, len(rel.bits), 200000):
            dom[i:i + 200000] = rel.bits[i:i + 200000].any(axis=1)
        avoid = ~dom.reshape(tuple(rel.steps), order="F")
        self.gap = ReachGrid("gap", rel.lb, e, rel.steps, vals_d, self.T, avoid=avoid, **kw2)
        # the gap while ONE arm stands (dwell, a hold, a stroke waiting for its hold): only the other arm moves it, at
        # most the plan's speed. Its reach stays in the cells where the relative safety controller certifies such a
        # move (2026-12-24, tube_cut: with the cells it certifies only at 10 mm/s, the gripper passing the standing
        # knife drove into a corner of the winning set where no move at 7.5 was certified and stopped)
        vmax, v3 = float(cfg.coop_defaults.u_max), float(cfg.coop_defaults.speed_3d_max)
        k = np.stack(np.unravel_index(np.arange(int(np.prod(rel.usteps))), tuple(rel.usteps), order="F"), axis=1)
        V = rel.ulb + k * rel.ueta
        slow = np.where(np.all(np.abs(V) <= vmax + 1e-9, axis=1) & (np.linalg.norm(V, axis=1) <= v3 + 1e-9))[0]
        byte, sh = slow // 8, (7 - slow % 8).astype(np.uint8)
        dom1 = np.zeros(len(rel.bits), bool)
        for i in range(0, len(rel.bits), 100000):
            dom1[i:i + 100000] = ((rel.bits[i:i + 100000][:, byte] >> sh) & 1).any(axis=1)
        # (2026-12-31) its inputs are the moving arm's moves under the tip-speed cap (safety.hardware_speed_cap, 3D),
        # not the product of the per-axis values (coop.joint_cap3d, default on): see cap_boxes
        self.cap3 = float(cfg.safety.hardware_speed_cap) if (cfg.get("coop_defaults") or {}).get("joint_cap3d", True) \
            else None
        self.gap1 = ReachGrid("gap (one arm standing)", rel.lb, e, rel.steps, vals_d[np.abs(vals_d) <= vmax + 1e-9],
                              self.T, avoid=~dom1.reshape(tuple(rel.steps), order="F"), cap3=self.cap3, **kw2)
        # each arm's OWN reach controller (its target, avoiding what its own safety controller does not certify: its
        # keep-outs and reach limits), on its safety controller's grid in its base frame: the middle and the gap do not
        # see one arm's keep-outs (rope_cut: the joint reach drove the gripper up into its reach limit and stopped)
        self.own = {}
        for a, ctrl in P_ctrls.items():
            av = ~ctrl.domain.reshape(tuple(ctrl.steps), order="F")
            self.own[a] = ReachGrid(a, ctrl.lb, float(ctrl.eta[0]), ctrl.steps, vals_d[np.abs(vals_d) <= um + 1e-9],
                                    self.T, avoid=av, **kwo)
        # (2026-12-31) one arm standing: the moving arm's reach on ITS OWN grid with the standing arm as a fixed body
        # (its own keep-outs + every cell whose gap to the standing tip is outside the relative domain): one table,
        # one specification, instead of the gap's and the own table ranked by the larger of the two (tube_cut: they
        # pointed different ways, around the knife's shaft and straight, and the gripper stood). coop.joint_stand
        self.stand_on = bool((cfg.get("coop_defaults") or {}).get("joint_stand", True))
        self.stand = {}
        self.log = log
        self.use_middle = False
        self.masks = {}                 # (coop.wax_avoid: per arm and wax state, the cells in the uncut wax)
        self.stats = {"steps": 0, "no_joint_move": 0, "reach_moves": 0, "not_won": 0, "terminal": 0, "ik_refused": 0}
        self.braking = {"right": False, "left": False}
        self._ugrid = {}
        log(f"  joint: middle grid {tuple(steps_c)} ({len(vals_c)} values per axis), gap grid {tuple(rel.steps)} "
            f"({len(vals_d)} values per axis, {int(dom.sum())} cells in the relative safety domain), T {self.T} s, "
            f"disturbance w {self.w:g} mm/s (posts grown {g1:.2f} mm, the gap {g2:.2f} mm), target +-{self.half} cells (gap +-{self.gap_half})")

    def tag(self):
        """What the tables depend on besides the config: for the startup cache's file name."""
        # ("_m": the file holds the avoid masks too, 2026-12-30; "_m2": and every target x mask of the own tables)
        return f"w{self.w:g}_T{self.T:g}_h{self.half}_g{self.gap_half}_m2" + (
            "" if self.cap3 is None else f"_c{self.cap3:g}") + ("_s" if self.stand_on else "") + (
            "" if (self.w_own, self.own_half) == (self.w, self.half) else f"_wo{self.w_own:g}_ho{self.own_half}")

    def grids(self):
        return {"middle": self.mid, "gap": self.gap, "gap1": self.gap1, **{f"own_{a}": g for a, g in self.own.items()},
                **{"stand_" + "_".join(str(v) for v in k): g for k, g in self.stand.items()}}

    def stand_grid(self, a, p_stand):
        """Arm a's reach grid while the other arm stands at p_stand (planning frame): a's own grid, inputs and keep-outs,
        and every cell whose gap to p_stand (d = p_right - p_left at the cell's centre, on the relative grid) is
        outside the one-arm-moving relative domain (gap1's avoid). Online (frozen) a
        standing point the startup run never had uses the nearest one's grid within a cell."""
        key = (a,) + tuple(int(v) for v in np.round(np.asarray(p_stand, float) * 100))
        g = self.stand.get(key)
        if g is not None:
            return g
        G0 = self.own[a]
        if G0.frozen:
            near = [k for k in self.stand if k[0] == a and max(abs(x - y) for x, y in zip(k[1:], key[1:])) <= 100 * G0.eta]
            if near:
                k = min(near, key=lambda k: sum(abs(x - y) for x, y in zip(k[1:], key[1:])))
                self.stand[key] = self.stand[k]
                return self.stand[key]
        rel, e = self.rel, float(G0.eta)
        er = float(rel.eta[0])
        sgn = 1.0 if a == "right" else -1.0
        Rp = np.pad(self.gap1.avoid, 1, constant_values=False)     # (outside the relative grid: the tips far apart)
        ix = []
        for i in range(3):
            pc = G0.lb[i] + np.arange(G0.steps[i]) * e - self.off[a][i]          # a's cell centres, planning frame
            dc = sgn * (pc - float(p_stand[i]))
            # (the relative cell of the cell's centre: this table ranks the moves, it does not certify them, so the
            # cell of the centre as the gap1 table has it; every overlapped cell closed the corridors, tube_cut)
            n = int(rel.steps[i])
            ix.append(np.clip(np.floor((dc - rel.lb[i]) / er + 0.5).astype(int), -1, n) + 1)
        A = Rp[np.ix_(ix[0], ix[1], ix[2])]
        ch = getattr(self, "chains", None)
        if ch is not None:
            # (coop.shaft_keepout) and every cell where the two instruments (exact chains, the standing one at
            # p_stand) come closer than the tools' distance + half a cell: the planner refuses those moves (tube_cut
            # 2026-12-31: the gripper's table led it under the knife's shaft, every move toward its target refused)
            free = np.argwhere(~(G0.avoid | A))
            if len(free):
                X = G0.lb + free * e - self.off[a]
                XS = np.repeat(np.asarray(p_stand, float)[None, :], len(X), axis=0)
                gap = ch.pair_gap(X, XS) if a == "right" else ch.pair_gap(XS, X)
                near = free[gap < ch.tool_min + e / 2.0]
                A = A.copy()
                A[tuple(near.T)] = True
        g = ReachGrid(f"{a} (other standing at {np.round(p_stand, 2).tolist()})", G0.lb, e, G0.steps, G0.vals, G0.T,
                      avoid=G0.avoid | A, keep=G0.keep, half=G0.half, grow=G0.grow, cap3=self.cap3)
        g.frozen = G0.frozen
        self.stand[key] = g
        return g

    def reset_stats(self):
        self.stats = {k: 0 for k in self.stats}

    def keep_all(self):
        """Online: keep every table (no eviction) so a table built at startup is never built again."""
        for g in self.grids().values():
            g.keep = 0

    def complete_own(self):
        """Online startup (2026-12-30, user: "prebuild the table before the run as normal in SCOTS"): each arm's OWN
        reach table for every target point the startup run had, with every avoid mask that run had for that arm (the
        wax states: the knife headed for a point at a state the model run never paired with it built that table in
        the run, a 0.16 s step over the 20 ms tick). Returns how many were built."""
        n = 0
        for a, g in self.own.items():
            tg = {k if len(k) == 3 else k[0] for k in g.cache}
            names = {k[1] for k in g.cache if len(k) == 2}
            for k in sorted(tg):
                goal = g.lb + np.array(k, float) * g.eta
                for name in sorted(names):
                    if (k, name) not in g.cache and (a, name) in self.masks:
                        g.levels(goal, (name, self.masks[(a, name)]))
                        n += 1
        return n

    def freeze(self):
        """Online: from now on a table that is not in memory is counted as late (see ReachGrid.late)."""
        for g in self.grids().values():
            g.frozen = True

    def late(self):
        return {n: list(g.late) for n, g in self.grids().items() if g.late}

    def reused(self):
        return {n: len(g.alias) for n, g in self.grids().items() if g.alias}

    def save(self, path):
        """Every table in memory, int16, compressed: {grid}|{i}_{j}_{k} -> levels; and every avoid mask:
        mask|{arm}|{name} -> cells."""
        out = {}
        for n, g in self.grids().items():
            for k, L in g.cache.items():
                k, x = (k, "") if len(k) == 3 else (k[0], "|" + k[1])
                out[f"{n}|{k[0]}_{k[1]}_{k[2]}{x}"] = L
        # (2026-12-30) and the avoid masks the tables were built with (the wax not yet cut, the block, the chains:
        # coop.solid_avoid): loaded without them, each strip's mask was computed in the run, a 70 - 190 ms step
        # over the 20 ms tick at every wax strip
        for (a, name), M in self.masks.items():
            out[f"mask|{a}|{name}"] = M
        np.savez_compressed(path, **out)
        return len(out)

    def load(self, path):
        d = np.load(path)
        gs = self.grids()
        for key in d.files:
            if key.startswith("mask|"):
                _, a, name = key.split("|", 2)
                self.masks[(a, name)] = d[key]
                continue
            n, k, *x = key.split("|")
            k = tuple(int(v) for v in k.split("_"))
            if n not in gs and n.startswith("stand_"):
                _, a, *c = n.split("_")
                gs[n] = self.stand_grid(a, np.array([int(v) for v in c], float) / 100.0)
            gs[n].cache[(k, x[0]) if x else k] = d[key]
        return len(d.files)

    def costs(self, goals, p, Ur, Ul, one=False, ex=None, post=False, stand=None):
        """(max, sum) of the two steps-to-go for every joint move (Ur[i], Ul[j]): arrays (nR, nL)."""
        cs = (goals["left"] + goals["right"]) / 2.0
        ds = goals["right"] - goals["left"]
        c = (p["left"] + p["right"]) / 2.0
        d = p["right"] - p["left"]
        D = (Ur[:, None, :] - Ul[None, :, :]).reshape(-1, 3)
        C = ((Ur[:, None, :] + Ul[None, :, :]) / 2.0).reshape(-1, 3)
        uD, iD = _unique_rows(D)
        uC, iC = _unique_rows(C)
        # (one arm standing: the slow-escape gap where it has the pair and the target, else the full one: the
        # tube's holds lie at the edge of the relative domain, which the standing arm's pair keeps only with escapes
        # at the cap, the wide pass)
        if stand is not None:
            G = None            # (one arm standing: the moving arm's stand grid holds the relative constraint)
        elif self.gap.frozen and not (self.gap.built(ds) and (not one or self.gap1.built(ds))):
            # (online, 2026-12-29, user: "reuse the controller of one arm for the other ... only the specification is
            # combined; prebuild the tables before the run as normal in SCOTS") a gap target the startup run never
            # had (wax_layers: the knife stopped where the model run never stood, the nozzle given right of way: a
            # 2.3 s table build in the run). No new table in the run: each arm's OWN reach table (prebuilt, to its
            # target point) ranks the moves and the relative SAFETY controller (prebuilt, pairs_ok) and the exact
            # shaft check still certify every pair, as the Frankas' separate controllers under one spec
            self.stats["gap_skipped"] = self.stats.get("gap_skipped", 0) + 1
            G = None
        else:
            G = self.gap1 if one and 0 < self.gap1.here(ds, d) < INF else self.gap
        val = (lambda T_, *a: T_.post_value(*a)) if post else (lambda T_, *a: T_.value(*a))
        vd = (val(G, ds, d, uD)[iD.ravel()].reshape(len(Ur), len(Ul)) if G is not None
              else np.zeros((len(Ur), len(Ul))))
        vc = self.mid.value(cs, c, uC)[iC.ravel()].reshape(len(Ur), len(Ul)) if self.use_middle else None
        ex = ex or {}
        own = {a: (stand[1] if stand is not None and stand[0] == a else self.own[a]) for a in ("right", "left")}
        for a, g_ in own.items():
            # (online, 2027-01-02, wax_layers with coop.brake_check: the run's path left the model run's and the
            # moving arm's stand table for a target was built in the run, a 1.2 s step) as the gap table above: a stand
            # table the startup run never built is not built in the run; the arm's OWN table (prebuilt, every target
            # point x mask) ranks its moves, the safety and relative controllers and the exact instrument check still
            # certify every pair
            if g_ is not self.own[a] and g_.frozen and not g_.built(goals[a] + self.off[a], ex.get(a)):
                self.stats["stand_skipped"] = self.stats.get("stand_skipped", 0) + 1
                own[a] = self.own[a]
        vr = val(own["right"], goals["right"] + self.off["right"], p["right"] + self.off["right"], Ur,
                 ex.get("right"))[:, None]
        vl = val(own["left"], goals["left"] + self.off["left"], p["left"] + self.off["left"], Ul,
                 ex.get("left"))[None, :]
        here = (G.here(ds, d) if G is not None else 0, self.mid.here(cs, c) if self.use_middle else 0,
                own["right"].here(goals["right"] + self.off["right"], p["right"] + self.off["right"],
                                  ex.get("right")),
                own["left"].here(goals["left"] + self.off["left"], p["left"] + self.off["left"], ex.get("left")))
        terms = [vd, vr, vl] + ([vc] if self.use_middle else [])
        mx = np.maximum.reduce([np.broadcast_to(t, vd.shape) for t in terms])
        return mx, sum(np.broadcast_to(t, vd.shape) for t in terms), here

    # ------------------------------------------------------------------ the joint move of one planning step
    def arm_moves(self, P, a, p, target, wp, hold_only, wide=False):
        """Arm a's moves its OWN SCOTS safety controller certifies at its tip, within what the task allows (its target
        point's speed, the 3D cap, a cut line, the blade plane, no uncut wax, trailing the blade). No ranking."""
        from .coop import OTHER, _seg_point
        c, dt = P.c, P.dt
        mem = getattr(P, "mem", None)
        if mem is not None:
            # SCOTS with memory (joint_limits.memory, online run): only the moves the runtime's filter certifies from
            # this arm's last move (one input step per axis; nova2scots/memspec.py), so the move is executed as it is
            from .memspec import brake
            safe = mem[a].safe_inputs(p[a] + P.off[a], P.u_prev[a])
            if not len(safe):                       # (outside the certificate: the runtime brakes, so does the plan)
                safe = brake(P.u_prev[a], mem[a].ueta)[None, :]
            if hold_only:                           # (to stand: brake, the slowest certified move)
                return safe[[int(np.argmin(np.linalg.norm(safe, axis=1)))]]
        else:
            safe = P.ctrl[a].safe_inputs(p[a] + P.off[a])
        if not len(safe):
            raise RuntimeError(f"joint: the {a} tip {p[a].tolist()} is outside its certified domain")
        zero = np.all(np.abs(safe) < 1e-9, axis=1)
        du = float(getattr(c, "du_max", 0) or 0)
        rl = float(getattr(c, "rate_limit", 0) or 0)
        self.braking[a] = False
        if hold_only and rl > 0:
            # (2027-01-01, the 20 ms joint acceleration) an arm told to stand brakes at coop.rate_limit per axis per step
            # (memspec.brake: each axis one du toward 0) when that move is certified and passes the task's rules
            # below (cut line, blade plane, wax, instrument keep-outs); standing at once stays the fallback (_step
            # ranks it after the brake)
            from .memspec import brake
            b = brake(P.u_prev[a], rl)
            hit = np.all(np.abs(safe - b) < 1e-9, axis=1) if np.any(np.abs(b) > 1e-9) else np.zeros(len(safe), bool)
            if not hit.any():
                if np.any(np.abs(b) > 1e-9):
                    self.stats["brake_refused"] = self.stats.get("brake_refused", 0) + 1
                return safe[zero] if zero.any() else safe
            safe, zero = safe[hit | zero], zero[hit | zero]
            self.braking[a] = True
        elif hold_only:
            return safe[zero] if zero.any() else safe
        cap = float(wp.step / dt if wp is not None else c.u_max)
        v3 = float(c.speed_3d_max)
        if wide:            # (as the planner's _wide: up to the hardware cap where nothing slower is certified)
            cap = v3 = float(P.cfg.safety.hardware_speed_cap)
        keep = np.all(np.abs(safe) <= cap + 1e-9, axis=1) & (np.linalg.norm(safe, axis=1) <= v3 + 1e-9)
        if getattr(c, "planar", False):
            keep &= np.abs(safe[:, 2]) < 1e-9
        nxt = p[a] + dt * safe
        free = wp is not None and wp.contact and (
            (bool(getattr(c, "free_cut", False)) and getattr(wp, "piece", None) is not None) or
            (P.blk is not None and getattr(wp, "cut", False)))   # (a wax slice, a leg through the silicone: only its
                                                                 # two ends are given, the cut is SCOTS's)
        if wp is not None and wp.straight and np.allclose(target, wp.p) and not free:
            if _seg_point(P.R[a].seg_from, wp.p, p[a]) <= 1.01:           # on its cut line: stays on it
                keep &= np.array([_seg_point(P.R[a].seg_from, wp.p, x) for x in nxt]) <= 1.01
        n = P.blade_n[a]
        if n is not None:                                                  # a blade in the sponge: within its plane
            touch = P.in_sponge(p[a])[0] | P.in_sponge(nxt)
            ref = P.anchor[a] if P.anchor[a] is not None else p[a]
            keep &= ~touch | (np.abs((nxt - ref) @ n) <= P.blade_tol + 1e-9)
        if P.wax is not None:
            if not P.wax_hit(a, p[a])[0]:
                keep &= ~P.wax_hit(a, nxt)                                 # not into the uncut wax
        if P.blk is not None and not P.blk_hit(a, p[a])[0]:
            keep &= ~P.blk_hit(a, nxt)                                     # not into the solid silicone
        if P.chains is not None:
            # (coop.shaft_keepout) the instrument not into the setup. A step moves the tip <= 1.7 mm and a point of
            # the instrument (pivoting about its port) <= ~2.5 times that: with 5 mm to spare no move can, and the
            # check (the slow part of a step: the control loop shares the interpreter) is skipped
            s_, w_ = P.chains.obstacle_gap(a, p[a])
            b_ = P.chains.blade_tube_gap(a, p[a])
            if s_[0] < P.chains.setup_min + 5.0 or w_[0] < P.chains.work_min + 5.0 or b_[0] < 5.0:
                if s_[0] >= P.chains.setup_min and w_[0] >= P.chains.work_min and b_[0] >= 0.0:
                    keep &= P.chains.obstacle_ok(a, nxt) | zero
            # (2027-01-01) the housing (chains.housing_margin: with the port allowance): a step moves the tip <= 1 mm
            # (the hardware cap), a housing point <= its lever times that; near the limit, no move that takes it
            # under the obstacles' distance or closer than it is
            hg, lv = P.chains.housing_margin(a, p[a])
            if hg[0] < P.chains.setup_min + 2.0 * lv[0] + 1.0:
                hn, _ = P.chains.housing_margin(a, nxt)
                keep &= (hn >= P.chains.setup_min) | (hn >= hg[0]) | zero
        lim = P.trail_limit(a, p)
        if lim is not None:                                                # never ahead of the blade along the cut
            t_ = np.asarray(P.R[a].wp.trail[0], float)
            keep &= (nxt @ t_ <= max(float(p[a] @ t_), lim) + 0.5) | zero
        if du > 0:                          # (as the planner: only while something smooth is left)
            smooth = np.all(np.abs(safe - P.u_prev[a]) <= du + 1e-9, axis=1)
            if (keep & smooth).any():
                keep &= smooth
        out = safe[keep]
        if self.braking[a]:
            out = safe[(keep & ~zero) | zero]
            if not (keep & ~zero).any():
                self.braking[a] = False
                self.stats["brake_refused"] = self.stats.get("brake_refused", 0) + 1
            else:
                self.stats["brake"] = self.stats.get("brake", 0) + 1
            return out
        if not len(out):
            return safe[zero] if zero.any() else safe[:0]
        return out

    @staticmethod
    def _stop_way(P, U):
        """(coop.rate_limit) the way (mm, per axis) each move still covers while the arm brakes to rest after it, one
        rate_limit per axis per step (zeros without a rate limit): the terminal approach ranks a move by where the arm
        would come to rest, so it slows into its point instead of arriving at full speed (scoring, 2027-01-01: the
        plan ended at 7.5 mm/s and the ramped stop ran 1.5 mm past its end)."""
        rl = float(getattr(P.c, "rate_limit", 0) or 0)
        if rl <= 0:
            return 0.0
        v = np.abs(U)
        k = np.floor((v - 1e-9) / rl).clip(min=0)
        return np.sign(U) * P.dt * (k * v - rl * k * (k + 1) / 2.0)

    def _joint_out(self, P, p, q, ur, ul):
        """{arm: (u, p_next, q_next, shaft_next)} of the pair, or None (an IK or singularity refusal)."""
        out = {}
        for a, u in (("right", ur), ("left", ul)):
            pn = np.round(p[a] + P.dt * u, 6)
            if np.all(np.abs(u) < 1e-9):
                qn = q[a]
            else:
                qn = P.arm[a].ik(pn + P.off[a], q[a])
                if qn is None or not P.arm[a].singularity_ok(qn):
                    return None
            out[a] = (u.copy(), pn, qn, P.shaft(a, qn))
        return out

    def _rate_limited(self, P, p, Ur, Ul, ir, il, ok, rl):
        """(2027-01-01, the 20 ms joint acceleration; coop.rate_limit) the picked pair's moves, each axis at most rl
        from the arm's last move (toward the pick): its indices when both are among the arm's moves (its safety
        controller's certified moves within the task's rules, arm_moves), the pair is certified (the relative
        controller) and the instruments keep their distance (as the pick's check); else None (the pick as it is)."""
        idx = []
        for U_, i_, a in ((Ur, ir, "right"), (Ul, il, "left")):
            up = P.u_prev[a]
            v = up + np.clip(U_[i_] - up, -rl, rl)
            hit = np.flatnonzero(np.all(np.abs(U_ - v) < 1e-9, axis=1))
            if not len(hit):
                return None
            idx.append(int(hit[0]))
        jr, jl = idx
        if (jr, jl) == (ir, il):
            return None
        if not ok[jr, jl] or not self._gap_ok(P, p, Ur[jr], Ul[jl]):
            return None
        return jr, jl

    @staticmethod
    def _box_ok(lb, eta, steps, X, e, test):
        """Boolean (len(X),): test(flat cell index) holds in every grid cell the box X +- e (per axis, e < eta) meets,
        and the box is inside the grid."""
        kc = np.floor((X - lb) / eta + 0.5).astype(int)
        klo = np.floor((X - e - lb) / eta + 0.5).astype(int)
        khi = np.floor((X + e - lb) / eta + 0.5).astype(int)
        res = np.all((klo >= 0) & (khi < steps), axis=1)
        for o in np.ndindex(3, 3, 3):
            kk = kc + (np.array(o) - 1)
            use = np.all((kk >= klo) & (kk <= khi), axis=1) & res
            if not use.any():
                continue
            kk = np.clip(kk[use], 0, steps - 1)
            res[use] &= test(kk[:, 0] + steps[0] * (kk[:, 1] + steps[1] * kk[:, 2]), use)
        return res

    def _ucode(self, P, a, U):
        """Flat index of each move of U on arm a's safety controller's input grid (None: no such grid)."""
        ctrl = P.ctrl[a]
        if getattr(ctrl, "allowed", None) is None or getattr(P, "mem", None) is not None:
            return None
        g = self._ugrid.get(a)
        if g is None:
            ulb = ctrl.inputs.min(0)
            ue = float(np.diff(np.unique(ctrl.inputs[:, 0]))[0])
            st = np.rint((ctrl.inputs.max(0) - ulb) / ue).astype(int) + 1
            g = self._ugrid[a] = (ulb, ue, st)
        ulb, ue, st = g
        k = np.rint((np.asarray(U, float).reshape(-1, 3) - ulb) / ue).astype(int)
        return k[:, 0] + st[0] * (k[:, 1] + st[1] * k[:, 2])

    def _own_brake_ok(self, P, a, p, U, rl, e):
        """(coop.brake_check) Boolean (len(U),): arm a's own safety controller certifies every move of its brake to
        rest after U (each axis one rate_limit toward 0 per step) and standing where it comes to rest, in every cell
        the tip can be in (the nominal motion +- e mm per axis per step). True where the controller has no cell
        table (not a SafetyController). Kept per tip position (_brake_ok's memo: a step's later passes reuse it)."""
        codes = self._ucode(P, a, U)
        if codes is None:
            return np.ones(len(U), bool)
        tab = self._own_tab[a]
        unk = tab[codes] < 0
        if unk.any():
            ctrl = P.ctrl[a]
            ulb, ue, st = self._ugrid[a]
            Uu = np.asarray(U, float)[unk]
            x = np.broadcast_to(np.asarray(p, float) + P.off[a], Uu.shape).copy()
            u = Uu.copy()
            res = np.ones(len(Uu), bool)
            cap = 0.99 * float(np.min(ctrl.eta))
            for k in range(int(np.ceil(np.abs(Uu).max() / rl - 1e-9))):
                x = x + P.dt * u
                u = u - np.clip(u, -rl, rl)
                j = np.rint((u - ulb) / ue).astype(int)
                j = j[:, 0] + st[0] * (j[:, 1] + st[1] * j[:, 2])
                res &= self._box_ok(ctrl.lb, ctrl.eta, ctrl.steps, x, min((k + 1 if self._grow else 1) * e, cap),
                                    lambda c, m, j=j: ctrl.allowed[c, j[m]])
            tab[codes[unk]] = res
        return tab[codes] == 1

    def _brake_ok(self, P, p, Ur, Ul, ok, rl, pick):
        """(2027-01-01, coop.brake_check; the 20 ms joint acceleration) Boolean (nR, nL), for the certified pairs in
        pick (the others False): after the pair both arms can brake to rest at coop.rate_limit per axis per step
        (memspec.brake), every pair of that brake certified by the relative controller and each move by the arm's
        own safety controller, and standing where they rest, in every cell the tips can be in (the nominal motion
        +- coop.brake_dev per step, relative; default the model's delta 2 w_max: online the planner reads the
        MEASURED tips, a nominal brake alone left the jumps, wax_layers). A pair with its brake certified leaves the
        brake's next pair, a step of at most rate_limit per axis, certified at the next step; the planner keeps to
        such pairs (wax_layers: the speed jumps were the relative controller certifying no small-step pair, the arms
        side by side at the edge of its set, where it allows only a fast escape). The arms' task rules (arm_moves)
        are not in it. A ranking, not a certificate of the 20 ms acceleration."""
        res = np.zeros(ok.shape, bool)
        ir, il = np.nonzero(ok & pick)
        if not len(ir):
            return res
        e = float(getattr(P.c, "brake_dev", 0) or 0) or P.dt * 2.0 * float(P.cfg.model.w_max)
        self._grow = bool(getattr(P.c, "brake_grow", False))   # (true: the box grows by e each brake step; wax_layers
        # 401 s, 1 spike; false, the box e at every step: 366 s, no spike)
        # (memo per tip positions: the check depends only on them and the pair, so a step's later passes, wide and
        # post (planner step() runs up to four), reuse what the first checked; the slow steps were those four passes)
        state = np.concatenate([np.asarray(p["right"], float), np.asarray(p["left"], float), [e, rl]]).tobytes()
        cr, cl = self._ucode(P, "right", Ur), self._ucode(P, "left", Ul)
        if getattr(self, "_bo_state", None) != state:
            self._bo_state = state
            self._own_tab = {a: np.full(int(np.prod(self._ugrid[a][2])) if a in self._ugrid else 1, -1, np.int8)
                             for a in ("right", "left")}
            self._bo_tab = (np.full(len(self._own_tab["right"]) * len(self._own_tab["left"]), -1, np.int8)
                            if cr is not None and cl is not None else None)
        if self._bo_tab is not None:
            code = cr[ir] * len(self._own_tab["left"]) + cl[il]
            unk = self._bo_tab[code] < 0
        else:
            code, unk = None, np.ones(len(ir), bool)
        jr, jl = ir[unk], il[unk]
        if len(jr):
            r = self._brake_pairs(P, p, Ur, Ul, jr, jl, rl, e)
            if code is not None:
                self._bo_tab[code[unk]] = r
            else:
                res[jr, jl] = r
                return res
        res[ir, il] = self._bo_tab[code] == 1
        return res

    def _brake_pairs(self, P, p, Ur, Ul, ir, il, rl, e):
        """_brake_ok for the pairs (Ur[ir], Ul[il]): Boolean (len(ir),)."""
        own_r = self._own_brake_ok(P, "right", p["right"], Ur, rl, e / 2.0)
        own_l = self._own_brake_ok(P, "left", p["left"], Ul, rl, e / 2.0)
        out = own_r[ir] & own_l[il]
        keep = np.flatnonzero(out)
        ir, il = ir[keep], il[keep]
        if not len(ir):
            return out
        rel = self.rel
        r = np.ones(len(ir), bool)
        d = np.broadcast_to(p["right"] - p["left"], (len(ir), 3)).copy()
        ur, ul = Ur[ir].copy(), Ul[il].copy()
        cap = 0.99 * float(np.min(rel.eta))
        K = int(np.ceil(max(np.abs(Ur).max(), np.abs(Ul).max()) / rl - 1e-9))
        for k in range(K):
            d = d + P.dt * (ur - ul)
            ur, ul = ur - np.clip(ur, -rl, rl), ul - np.clip(ul, -rl, rl)
            j = np.rint((ur - ul - rel.ulb) / rel.ueta).astype(int)
            r &= np.all((j >= 0) & (j < rel.usteps), axis=1)
            j = np.clip(j, 0, rel.usteps - 1)
            j = j[:, 0] + rel.usteps[0] * (j[:, 1] + rel.usteps[1] * j[:, 2])
            r &= self._box_ok(rel.lb, rel.eta, rel.steps, d, min((k + 1 if self._grow else 1) * e, cap),
                              lambda c, m, j=j: ((rel.bits[c, j[m] >> 3] >> (7 - (j[m] & 7))) & 1).astype(bool))
        out[keep] = r
        return out

    @staticmethod
    def _gap_ok(P, p, ur, ul):
        """The instruments' exact check of the pick (_step): a pair closer than the tools' distance must not shrink the
        gap."""
        if P.chains is None or P.zrel is not None:
            return True
        gap_now = float(P.chains.pair_gap(p["right"], p["left"])[0])
        if gap_now >= P.chains.tool_min + 10.0:
            return True
        g = float(P.chains.pair_gap((p["right"] + P.dt * ur)[None], (p["left"] + P.dt * ul)[None])[0])
        return not (g < P.chains.tool_min and g < gap_now - 1e-6)

    def step(self, P, p, q, s, targets, waiting):
        """The joint move {arm: (u, p_next, q_next, shaft_next)} of both arms, or None (no certified joint move).
        First at the plan's speeds; where SCOTS certifies no joint move there (or only both standing while one may
        go), up to the hardware cap (the edge of the relative winning set: one arm standing, the other needs 10 mm/s
        on one axis to be certified, see coop _wide)"""
        from .coop import ARMS
        self.stats["steps"] += 1
        self._am_memo = {}          # (the arms' moves of this step, per pass speed: its post passes reuse them)
        self._brake_held = False
        out = self._step(P, p, q, s, targets, waiting, False)
        # (coop.brake_check) both stand at the plan's speeds with the brake preference on: the passes at the hardware
        # cap are skipped (their faster moves brake no smoother; wax_layers: they found a move in 0 of 166 such steps,
        # and the four passes took 60 - 95 ms, over the online lead of 60 ms); the post rule at the plan's speeds stays
        held = self._brake_held
        if out is None or (all(np.all(np.abs(out[a][0]) < 1e-9) for a in ARMS) and not all(waiting.values())
                           and not held):
            wide = self._step(P, p, q, s, targets, waiting, True)
            if wide is not None and (out is None or any(np.any(np.abs(wide[a][0]) > 1e-9) for a in ARMS)):
                self.stats["wide"] = self.stats.get("wide", 0) + 1
                out = wide
        if out is not None and not all(waiting.values()) and all(np.all(np.abs(out[a][0]) < 1e-9) for a in ARMS):
            # (2026-12-31) both stand while one may go, at the plan's speeds and at the cap: rank by SCOTS's own rule
            # (post_value, the values over each move's post) instead of the interpolated values
            for wide in ((False,) if held else (False, True)):
                alt = self._step(P, p, q, s, targets, waiting, wide, post=True)
                if alt is not None and any(np.any(np.abs(alt[a][0]) > 1e-9) for a in ARMS):
                    self.stats["post_rule"] = self.stats.get("post_rule", 0) + 1
                    out = alt
                    break
        if out is None:
            self.stats["no_joint_move"] += 1
        return out

    def _step(self, P, p, q, s, targets, waiting, wide, post=False):
        from .coop import ARMS
        dt = P.dt
        goals = {a: np.asarray(targets[a], float) for a in ARMS}
        if P.blk is not None:           # (coop.block_keepout) the knife making way in the middle of a cut leg
            k = P.blk["knife"]
            P.blk["yield"] = (not P.R[k].done) and not waiting[k] and not np.allclose(goals[k], P.R[k].wp.p)
        memo = getattr(self, "_am_memo", None)
        U = {}
        for a in ARMS:
            if memo is not None and (a, wide) in memo:
                U[a], self.braking[a] = memo[(a, wide)]
            else:
                U[a] = self.arm_moves(P, a, p, goals[a], None if P.R[a].done else P.R[a].wp, waiting[a], wide)
                if memo is not None:
                    memo[(a, wide)] = (U[a], self.braking[a])
        # the joint target: an arm that stands (dwell, rendezvous, a stroke waiting for its hold, finished) has its
        # target where it stands (2026-12-24, tube_cut: with the knife's cut end as its target while it waited, the
        # gap's target was the knife at the end of its cut and the gripper stopped 4 mm short of its hold)
        goals = {a: (P.stand_point(a, p) if waiting[a] else goals[a]) for a in ARMS}
        if any(not len(U[a]) for a in ARMS):
            return None
        one = any(waiting[a] for a in ARMS) and not all(waiting[a] for a in ARMS)
        ex = {a: P.solid_avoid(a) for a in ARMS}       # (coop.free_cut: the uncut wax in the arm's own table)
        stand = None
        if self.stand_on and one:       # (the moving arm's grid with the standing arm at its stand point, stand_grid)
            self.chains = P.chains
            am = next(a for a in ARMS if not waiting[a])
            stand = (am, self.stand_grid(am, goals[next(a for a in ARMS if waiting[a])]))
        here = self.costs(goals, p, np.zeros((1, 3)), np.zeros((1, 3)), one, ex, stand=stand)[2]
        here = here[:1] + here[2:] + (here[1:2] if self.use_middle else ())
        if not wide and not post:
            self.last_here = int(max(here))         # (the planner's progress check, coop: SCOTS's steps-to-go)
        own_here = {"right": here[1], "left": here[2]}
        term = {a: np.zeros(len(U[a])) for a in ARMS}
        for a in ARMS:      # terminal approach: in its own target box (or within 1.5 cells of its point) an arm goes
            err = goals[a] - p[a]       # straight for its exact point (the reach controllers' target is a box)
            if not waiting[a] and (own_here[a] == 0 or np.abs(err).max() <= 1.5 * float(self.rel.eta[0])) \
                    and np.abs(err).max() > 1e-9:
                e = np.linalg.norm(goals[a] - (p[a] + dt * U[a] + self._stop_way(P, U[a])), axis=1)  # (L2: with the largest axis error
                # alone, a move that closes another axis first tied with standing, wax: the knife below its slice start)
                term[a] = e - e.min()       # (first the certified pairs closest to its point: a hard restriction to
                self.stats["terminal"] += 1  # the closest moves left none certified, wax: the knife at its slice)
        Ur, Ul = U["right"], U["left"]
        if P.zrel is not None:      # (coop.shaft_zones: the zone's SCOTS controller, zoned.py; crossing moves both)
            ok = P.zrel.step_pairs_ok(p["right"], p["right"] - p["left"], Ur, Ul, dt)
            self.stats["zone_switches"] = P.zrel.stats["zone_switches"]
        else:
            ok = self.rel.pairs_ok(p["right"] - p["left"], Ur, Ul)
        if not ok.any():
            return None
        mx, sm, _ = self.costs(goals, p, Ur, Ul, one, ex, post, stand)
        if max(here) >= int(INF):
            self.stats["not_won"] += 1
        smooth = (np.abs(Ur - P.u_prev["right"]).sum(1)[:, None] + np.abs(Ul - P.u_prev["left"]).sum(1)[None, :])
        effort = np.linalg.norm(Ur, axis=1)[:, None] + np.linalg.norm(Ul, axis=1)[None, :]
        # (coop.tie_direct, 2026-12-26, wax free_cut: a sideways drift off the slice's line is an exact tie in the
        # tables, the per-axis time, and the smoothness tie-break kept the knife's arrival drift going for 17 mm:
        # among equal table values, first the moves that end nearest the targets in a straight line)
        direct = 0.0
        if getattr(P.c, "tie_direct", False):
            # ("cut": only for an arm on a cut, a target point in contact; on its way between cuts the smoothest of
            # the equal moves, as before: there the direct pick reversed an axis on 5 - 13 % of the steps)
            on = {a: P.c.tie_direct != "cut" or (not P.R[a].done and (P.R[a].wp.contact or P.R[a].wp.keep))
                  for a in ARMS}      # (keep: work points, the nozzle's sweep rows: with the smooth pick it drifted
                                      # 3 mm under its row into the wax's margin, 2026-12-26)
            direct = (on["right"] * np.linalg.norm(goals["right"] - (p["right"] + dt * Ur), axis=1)[:, None]
                      + on["left"] * np.linalg.norm(goals["left"] - (p["left"] + dt * Ul), axis=1)[None, :])
            direct = (direct - direct[ok].min()) * 1e2
        # (2027-01-01, tube_cut with the knife port moved: the gripper 0.6 mm from its hold circled for good: the
        # moves toward the point touched the stand grid's ranking-only margin around the standing knife, INF, and an
        # INF table value (3e10) outranked the terminal term (1e9 per mm). The terminal term now comes first even over
        # INF: the moves are still the certified ones (arm_moves: the safety controller and the planner's setup
        # rules), the pairs the relative controller's, and the exact instrument check below refuses a closer pair)
        key = np.where(ok, (term["right"][:, None] + term["left"][None, :]) * 1e13 + mx.astype(float) * 1e6
                       + sm * 1e3 + direct + smooth * 1e-1 + effort * 1e-3, np.inf)
        # (2027-01-01, the 20 ms joint acceleration) an arm braking to stand (arm_moves): its brake first, standing at
        # once only when no pair with the brake is certified
        for a, U_, ax in (("right", Ur, 0), ("left", Ul, 1)):
            if self.braking.get(a):
                z = np.all(np.abs(U_) < 1e-9, axis=1)
                key = key + (1e16 * z[:, None] if ax == 0 else 1e16 * z[None, :])
        rl = float(getattr(P.c, "rate_limit", 0) or 0)
        bo = None
        if rl > 0 and P.zrel is None and getattr(P.c, "brake_check", False):
            # (coop.brake_check) first the pairs after which both arms can still brake smoothly (_brake_ok); where no
            # certified pair has one, the ranking as before
            # (only the 256 best-ranked certified pairs and the small-step ones are checked: the step stays fast)
            pick = np.zeros(ok.shape, bool)
            fin = np.flatnonzero(np.isfinite(key.ravel()))
            pick.flat[fin[np.argsort(key.flat[fin])[:256]]] = True
            pick |= (np.all(np.abs(Ur - P.u_prev["right"]) <= rl + 1e-9, axis=1)[:, None]
                     & np.all(np.abs(Ul - P.u_prev["left"]) <= rl + 1e-9, axis=1)[None, :])
            bo = self._brake_ok(P, p, Ur, Ul, ok, rl, pick)
            if bo[ok].any():
                key = key + np.where(bo, 0.0, 1e15)
                self.stats["brake_ok"] = self.stats.get("brake_ok", 0) + 1
            else:
                bo = None
                self.stats["brake_none"] = self.stats.get("brake_none", 0) + 1
        if P.chains is not None and P.zrel is None:
            # (coop.shaft_keepout) the two instruments' surfaces >= the tools' distance (exact, nova2scots/chains.py),
            # among the best-ranked pairs (the pick's order; a pair closer than now is refused, one already closer
            # may move apart: the gap must not shrink)
            gap_now = float(P.chains.pair_gap(p["right"], p["left"])[0])
            flat = np.argsort(key, axis=None)[:256] if gap_now < P.chains.tool_min + 10.0 else np.zeros(0, int)
            flat = flat[np.isfinite(key.flat[flat])]
            if len(flat):
                ir_, il_ = np.unravel_index(flat, key.shape)
                g = P.chains.pair_gap(p["right"] + dt * Ur[ir_], p["left"] + dt * Ul[il_])
                bad = (g < P.chains.tool_min) & (g < gap_now - 1e-6)
                key.flat[flat[bad]] = np.inf
                self.stats["shaft_refused"] = self.stats.get("shaft_refused", 0) + int(bad.sum())
                if bad.all():
                    key[:] = np.inf
        smooth_pairs = None
        if rl > 0:
            sr = np.all(np.abs(Ur - P.u_prev["right"]) <= rl + 1e-9, axis=1)
            sl = np.all(np.abs(Ul - P.u_prev["left"]) <= rl + 1e-9, axis=1)
            smooth_pairs = sr[:, None] & sl[None, :]
        for _ in range(50):
            i = int(np.argmin(key))
            if not np.isfinite(key.flat[i]):
                break
            ir, il = np.unravel_index(i, key.shape)
            picks = [(ir, il)]
            if rl > 0:
                lim = self._rate_limited(P, p, Ur, Ul, ir, il, ok, rl)
                if lim is not None and bo is not None and bo[ir, il] and not bo[lim]:
                    lim = None          # (the limited pair would lose the smooth brake: the best smooth pair next)
                if lim is not None:
                    picks.insert(0, lim)
                elif smooth_pairs is not None:
                    # (the pick's limited pair is not certified or too close: the best-ranked pair of moves both
                    # within rate_limit of the last ones next, the pick's jump only when there is none)
                    ks = np.where(smooth_pairs, key, np.inf)
                    for js in np.argsort(ks, axis=None)[:8]:
                        if not np.isfinite(ks.flat[js]):
                            break
                        jr, jl = (int(x) for x in np.unravel_index(js, key.shape))
                        if self._gap_ok(P, p, Ur[jr], Ul[jl]):
                            picks.insert(0, (jr, jl))
                            break
            for jr, jl in picks:
                out = self._joint_out(P, p, q, Ur[jr], Ul[jl])
                if out is not None:
                    break
            if out is not None:
                if mx[ir, il] < max(here):
                    self.stats["reach_moves"] += 1
                if bo is not None and not wide and not post:
                    self._brake_held = all(np.all(np.abs(out[a][0]) < 1e-9) for a in ARMS)
                if rl > 0:
                    jump = any(np.abs(out[a][0] - P.u_prev[a]).max() > rl + 1e-9 for a in ARMS)
                    k_ = "rate_jump" if jump else ("rate_limited" if (jr, jl) != (ir, il) else "rate_ok")
                    self.stats[k_] = self.stats.get(k_, 0) + 1
                    if jump:        # (why: an arm's own controller / its task rules left no small step, the relative
                        why = None  # controller certified no small-step pair, or the instrument gap / IK refused them)
                        for a, sa in (("right", sr), ("left", sl)):
                            if why is None and not sa.any():
                                sf = P.ctrl[a].safe_inputs(p[a] + P.off[a])
                                own_ = np.all(np.abs(sf - P.u_prev[a]) <= rl + 1e-9, axis=1).any()
                                why = f"jump_{'rules' if own_ else 'own'}_{a}"
                        if why is None:
                            why = "jump_relative" if not (ok & smooth_pairs).any() else "jump_gap_ik"
                        self.stats[why] = self.stats.get(why, 0) + 1
                return out
            self.stats["ik_refused"] += 1
            key[ir, il] = np.inf
        return None

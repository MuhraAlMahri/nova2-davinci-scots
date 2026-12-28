"""
The relative SCOTS safety controller PER ZONE of the right tip (coop.shaft_zones; user 2026-12-28: "i want u to know the
positions of the shafts and forbid anything where the shafts are too close, rather than forbid anything even if it
could be safe"; "as long as it is pure scots and real time for online runs").

Why zones. The relative controller (relative.py) has the tips' gap d = p_right - p_left as its state. Each shaft runs
from its tip to its own port, so the two shafts' distance depends on where the tips are, not only on d: one chain at a
fixed lean is right in one place and wrong in another (tube_cut: 17 mm apart at one spot, touching at another, same d).

Per zone. z: a box of coop.shaft_zone_mm (default 10 mm) of the right tip, grown by coop.shaft_zone_overlap (1 mm)
on every side. d: the relative cell (2.5 mm). Inputs v = u_right - u_left, as relative.py.
    unsafe(z, d)  some pose with the right tip in z's grown box, both tips in their own arms' certified domains (their
                  own safety controllers keep them there) and right - left in the cell of d has the two instruments'
                  real chains (chains.py: tool, wrist, shaft to the housing end, capsules of the shaft radius) closer
                  than gap_min (tools.threshold + coop.tip_buffer). Branch and bound over the box: the gap at a box
                  centre bounds it over the box (Lipschitz: coop.shaft_zone_lip = [both tips moved together, the left
                  tip alone]; measured over the domains at most 0.78 and 1.00; default 1.0 and 1.1), the tip box or the cell
                  halved until that bound is under coop.shaft_zone_leaf mm (1).
    S(z)          SCOTS's maximal safety fixed point on d avoiding unsafe(z) (relative.py's posts: the move and both
                  arms' disturbance): zone z's relative safety controller.
Switching (online, by the measured right tip). The controller in use is that of the current zone; it changes when the
right tip leaves the current zone's grown box (hysteresis: the overlap). A step's pair is certified by the current
zone's controller; a right move that may leave that box (its drift w_max dt included) also by the controller of every
zone it may end in, so the next controller starts with d in its certified set. Each zone's controller is SCOTS's; the
switching is this rule. (One SCOTS abstraction over (zone, d) instead does not work: it cannot tell how long the tip
stays in a zone, so every zone's set must hold in its neighbours' and all of them shrink to the worst case: tried,
2026-12-28, 408 zones all equal.)
Tested (tube_cut, 154k random poses of both arms in their domains): 0 certified poses too close (the one controller at
a fixed lean: 8403); safe poses refused 16.6k of 99.6k, 3.1k of them with >= 5 mm to spare.

Built once per configuration with a small C kernel (zoned_kernel.c, gcc + OpenMP, coop.shaft_zone_threads threads)
and cached in results/cache/controllers/zoned_<hash>.npz.
"""

import ctypes
import hashlib
import json
import subprocess
import time
from pathlib import Path

import numpy as np

from . import relative
from .synthesis import CACHE, grid_steps

SRC = Path(__file__).with_name("zoned_kernel.c")
_SHARED = {}


def _lib():
    src = SRC.read_bytes()
    so = CACHE / f"zoned_kernel_{hashlib.sha1(src).hexdigest()[:10]}.so"
    if not so.exists():
        so.parent.mkdir(parents=True, exist_ok=True)
        tmp = so.with_suffix(".tmp.so")
        r = subprocess.run(["gcc", "-O3", "-march=native", "-fopenmp", "-shared", "-fPIC", str(SRC), "-o", str(tmp),
                            "-lm"], capture_output=True, text=True)
        if r.returncode != 0:
            raise RuntimeError(f"zoned: gcc failed:\n{r.stderr}")
        tmp.rename(so)
    lib = ctypes.CDLL(str(so))
    P = np.ctypeslib.ndpointer
    f64, i32, u8 = (P(dtype=t, flags="C_CONTIGUOUS") for t in (np.float64, np.int32, np.uint8))
    lib.zone_free.restype = ctypes.c_long
    lib.zone_free.argtypes = [f64, f64, f64, ctypes.c_double, i32, f64, f64, i32, u8, f64, i32, i32, u8, f64, i32,
                              f64, u8, ctypes.c_int]
    lib.pre_step.restype = ctypes.c_long
    lib.pre_step.argtypes = [u8, u8, i32, i32, ctypes.c_int, ctypes.c_int]
    return lib


def _chain_vec(chains, a):
    v = np.zeros(17)
    if chains.kind[a] == "port":
        v[0], v[1:4], v[4] = 0, chains.port[a], chains.L[a]
    else:
        v[0] = 1
        v[5:17] = np.asarray(chains.offs[a], float).reshape(-1)
    return v


def _integral(dom3):
    I = np.zeros(tuple(np.asarray(dom3.shape) + 1), np.int32)
    I[1:, 1:, 1:] = dom3.astype(np.int32).cumsum(0).cumsum(1).cumsum(2)
    return I


class ZonedRelative:
    def __init__(self, cfg, gap_min, eta, ctrls, off, chains, zone_mm=10.0, lip=(1.0, 1.1), hmin=1.0, threads=8,
                 overlap=1.0, log=print):
        self.cfg, self.gap_min, self.log = cfg, float(gap_min), log
        ws = cfg.task.workspace
        lo = np.array([ws.x[0] - ws.x[1], ws.y[0] - ws.y[1], ws.z[0] - ws.z[1]], float)
        e = float(eta)
        # the relative grid and inputs exactly as relative.RelativeProblem (float32 corners, F order)
        pr = relative.RelativeProblem.__new__(relative.RelativeProblem)
        pr.delta, pr.w_max = float(cfg.timing.delta), 2.0 * float(cfg.model.w_max)
        pr.steps = grid_steps(lo, -lo, e)
        pr.lb, pr.eta = lo.astype(np.float32), np.full(3, e, np.float32)
        um, eu = 2.0 * float(cfg.grid.u_max), float(cfg.grid.eta_u)
        pr.ulb, pr.uub, pr.ueta = np.full(3, -um, np.float32), np.full(3, um, np.float32), np.full(3, eu, np.float32)
        pr.usteps = (np.floor((pr.uub - pr.ulb) / pr.ueta) + 1).astype(int)
        pr.n_u = int(np.prod(pr.usteps))
        self.lb, self.eta, self.steps = pr.lb.astype(float), e, np.asarray(pr.steps, int)
        self.ulb, self.ueta, self.usteps = pr.ulb.astype(float), pr.ueta.astype(float), np.asarray(pr.usteps, int)
        self.n_u, self.n_x = pr.n_u, int(np.prod(self.steps))
        k = np.stack(np.unravel_index(np.arange(pr.n_u), tuple(pr.usteps), order="F"), axis=1)
        V = pr.ulb + k * pr.ueta
        feas = relative.feasible_inputs(cfg, V)
        win = pr.windows()
        order = np.flatnonzero(feas)
        order = order[np.argsort(np.linalg.norm(V[order], axis=1), kind="stable")]     # v = 0 first, then the slow
        self.inp = order
        self.win = np.array([[win[k[m, 0]][0], win[k[m, 0]][1], win[k[m, 1]][0], win[k[m, 1]][1], win[k[m, 2]][0],
                              win[k[m, 2]][1]] for m in order], np.int32)
        # the zones: boxes of zone_mm over the right tip's certified domain (world)
        cr = ctrls["right"]
        dom_r = cr.domain.reshape(tuple(cr.steps), order="F")
        idx = np.argwhere(dom_r)
        wlo = cr.lb + idx.min(0) * cr.eta - off["right"] - cr.eta / 2.0
        whi = cr.lb + idx.max(0) * cr.eta - off["right"] + cr.eta / 2.0
        self.zmm, self.ov = float(zone_mm), float(overlap)
        self.wd = float(cfg.timing.delta) * float(cfg.model.w_max)      # the right tip's drift in a step (mm)
        self.zlo = wlo
        self.zn = np.maximum(1, np.ceil((whi - wlo) / self.zmm - 1e-9).astype(int))
        self.lip, self.hmin, self.threads = tuple(float(x) for x in lip), float(hmin), int(threads)
        self.chains, self.ctrls, self.off = chains, ctrls, off
        h = self._key()
        self.path = CACHE / "controllers" / f"zoned_{h}.npz"
        if self.path in _SHARED:                # (online: several planners, one copy of the tables)
            self.S, self.meta = _SHARED[self.path]
        elif self.path.exists():
            z = np.load(self.path, allow_pickle=True)
            S_all = z["S"]                      # (once: each z["S"] reads the whole array again)
            self.S = {int(q): S_all[i] for i, q in enumerate(z["zones"])}
            self.meta = z["meta"].item()
        else:
            self._build()
        _SHARED[self.path] = (self.S, self.meta)
        self.reach = set(self.S)
        self.memo = {}
        self.cur = None                 # the zone whose controller is in use (online state)
        self.stats = {"zone_switches": 0, "lookups": 0, "crossing_moves": 0}
        m = self.meta
        log(f"  zoned relative: {m['zones']} zones of {self.zmm:g} mm (right tip), {m['free_cells_mean']:.0f} free cells "
            f"per zone on average of {self.n_x}; certified (mean) {m['domain_mean']:.0f}; built in {m['seconds']:.0f} s")

    # ------------------------------------------------------------------ build
    def _key(self):
        dom = {a: hashlib.sha1(np.packbits(c.domain).tobytes()).hexdigest()[:12] for a, c in self.ctrls.items()}
        blob = json.dumps([2, relative._key(self.cfg, self.gap_min, self.eta), self.zmm, self.ov, self.lip, self.hmin,
                           {a: _chain_vec(self.chains, a).tolist() for a in ("right", "left")}, self.chains.r, dom,
                           {a: np.asarray(o, float).tolist() for a, o in self.off.items()},
                           hashlib.sha1(SRC.read_bytes()).hexdigest()], sort_keys=True, default=str)
        return hashlib.sha1(blob.encode()).hexdigest()[:12]

    def zone_box(self, q):
        k = np.array(np.unravel_index(q, tuple(self.zn), order="F"))
        lo = self.zlo + k * self.zmm
        return lo, lo + self.zmm

    def _build(self):
        t0 = time.monotonic()
        lib = _lib()
        thr = self.gap_min
        doms = {}
        for a in ("right", "left"):
            c = self.ctrls[a]
            d3 = c.domain.reshape(tuple(c.steps), order="F")
            I = np.ascontiguousarray(_integral(d3).transpose(2, 1, 0)).reshape(-1)   # I[i + X (j + Y k)]
            dflat = np.ascontiguousarray(c.domain.astype(np.uint8))
            dv = np.r_[np.asarray(c.lb, float), float(c.eta[0]), np.asarray(self.off[a], float)]
            doms[a] = (I, dflat, dv, np.asarray(c.steps, np.int32))
        chR, chL = _chain_vec(self.chains, "right"), _chain_vec(self.chains, "left")
        par = np.array([thr, 2.0 * self.chains.r, self.lip[0], self.lip[1], self.hmin])
        dlb = np.ascontiguousarray(self.lb)
        dst = np.asarray(self.steps, np.int32)
        cr = self.ctrls["right"]
        Ir = doms["right"][0]
        # reachable zones: some right domain cell box meets the zone box
        nz = int(np.prod(self.zn))
        d3r = cr.domain.reshape(tuple(cr.steps), order="F")
        I3 = _integral(d3r)
        reach = []
        for q in range(nz):
            lo, hi = self.zone_box(q)
            lo, hi = lo - self.ov, hi + self.ov
            a = np.maximum(0, np.ceil((lo + self.off["right"] - cr.lb) / cr.eta - 0.5 - 1e-9).astype(int))
            b = np.minimum(cr.steps - 1, np.floor((hi + self.off["right"] - cr.lb) / cr.eta + 0.5 + 1e-9).astype(int))
            if np.any(a > b):
                continue
            b = b + 1
            s = (I3[b[0], b[1], b[2]] - I3[a[0], b[1], b[2]] - I3[b[0], a[1], b[2]] - I3[b[0], b[1], a[2]]
                 + I3[a[0], a[1], b[2]] + I3[a[0], b[1], a[2]] + I3[b[0], a[1], a[2]] - I3[a[0], a[1], a[2]])
            if s > 0:
                reach.append(q)
        self.reach = set(reach)
        self.log(f"  zoned relative: {len(reach)} zones of {self.zmm:g} mm hold the right tip's domain "
                 f"({tuple(self.zn)} boxes); unsafe cells per zone (real chains, gap < {thr:g} mm) ...")
        S, free_n, evals = {}, [], 0
        for i, q in enumerate(reach):
            lo, hi = self.zone_box(q)
            lo, hi = lo - self.ov, hi + self.ov
            out = np.empty(self.n_x, np.uint8)
            evals += lib.zone_free(np.ascontiguousarray(lo), np.ascontiguousarray(hi), dlb, self.eta, dst, chR, chL,
                                   *doms["right"], *doms["left"], par, out, self.threads)
            S[q] = out
            free_n.append(int(out.sum()))
        t1 = time.monotonic()
        self.log(f"  zoned relative: unsafe sets in {t1 - t0:.0f} s ({evals / 1e6:.0f} M gap evaluations); "
                 f"fixed point ...")
        rounds = 0
        for q in reach:                         # each zone's own safety fixed point (SCOTS, on d)
            while lib.pre_step(S[q].copy(), S[q], dst, self.win, len(self.win), self.threads):
                rounds += 1
        dom_n = [int(S[q].sum()) for q in reach]
        self.S = {q: np.packbits(S[q]) for q in reach}
        self.meta = {"zones": len(reach), "rounds": rounds, "seconds": round(time.monotonic() - t0, 1),
                     "unsafe_seconds": round(t1 - t0, 1), "evals": int(evals), "free_cells_mean": float(np.mean(free_n)),
                     "domain_mean": float(np.mean(dom_n)), "domain_min": int(min(dom_n)), "gap_min": thr,
                     "zone_mm": self.zmm, "overlap": self.ov, "lip": self.lip, "hmin": self.hmin}
        self.path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(self.path, zones=np.array(reach), S=np.stack([self.S[q] for q in reach]),
                            meta=np.array(self.meta, dtype=object))
        self.log(f"  zoned relative: fixed points ({rounds} rounds in all); {self.meta['domain_mean']:.0f} certified cells per "
                 f"zone on average (min {self.meta['domain_min']}); {self.meta['seconds']:.0f} s")

    def union_domain(self):
        """(n_x,) bool: the cells some zone certifies (for the reach tables' avoid sets: ranking, not safety)."""
        u = None
        for s in self.S.values():
            u = s.copy() if u is None else np.bitwise_or(u, s, out=u)
        return np.unpackbits(u, count=self.n_x).astype(bool)

    # ------------------------------------------------------------------ online
    def zone(self, p_right):
        """The zone whose box (without the overlap) holds p_right."""
        k = np.floor((np.asarray(p_right, float) - self.zlo) / self.zmm).astype(int)
        k = np.clip(k, 0, self.zn - 1)
        return int(k[0] + self.zn[0] * (k[1] + self.zn[1] * k[2]))

    def _inside(self, q, P, shrink=0.0):
        lo, hi = self.zone_box(q)
        P = np.atleast_2d(P)
        return np.all((P >= lo - self.ov + shrink) & (P <= hi + self.ov - shrink), axis=1)

    def update(self, p_right):
        """Switch controllers only when the right tip has left the current zone's box with its overlap."""
        if self.cur is None or not self._inside(self.cur, p_right)[0]:
            q = self.zone(p_right)
            if self.cur is not None and q != self.cur:
                self.stats["zone_switches"] += 1
            self.cur = q
        return self.cur

    def cell(self, d):
        k = np.floor((np.asarray(d, float) - self.lb) / self.eta + 0.5).astype(int)
        return None if (np.any(k < 0) or np.any(k >= self.steps)) else k

    def mask(self, q, d):
        """Boolean (n_u,): the inputs v = u_right - u_left zone q's SCOTS controller certifies at the cell of d."""
        k = self.cell(d)
        key = (q, None if k is None else tuple(k))
        if key in self.memo:
            return self.memo[key]
        if len(self.memo) > 64:
            self.memo.clear()
        self.stats["lookups"] += 1
        m = np.zeros(self.n_u, bool)
        if k is not None and q in self.reach:
            S = self.S[q]
            flat = int(k[0] + self.steps[0] * (k[1] + self.steps[1] * k[2]))
            if (S[flat >> 3] >> (7 - (flat & 7))) & 1:
                o0, o1 = int(self.win[:, 0::2].min()), int(self.win[:, 1::2].max())
                r = np.arange(o0, o1 + 1)
                ii, jj, kk = np.meshgrid(k[0] + r, k[1] + r, k[2] + r, indexing="ij")
                inside = (ii >= 0) & (jj >= 0) & (kk >= 0) & (ii < self.steps[0]) & (jj < self.steps[1]) & \
                         (kk < self.steps[2])
                fl = np.where(inside, ii + self.steps[0] * (jj + self.steps[1] * kk), 0)
                B = np.where(inside, (S[fl >> 3] >> (7 - (fl & 7))) & 1, 0).astype(np.int32)
                I = _integral(B)
                w = self.win - o0
                a0, b0, a1, b1, a2, b2 = (w[:, i] for i in range(6))
                b0, b1, b2 = b0 + 1, b1 + 1, b2 + 1
                s = (I[b0, b1, b2] - I[a0, b1, b2] - I[b0, a1, b2] - I[b0, b1, a2]
                     + I[a0, a1, b2] + I[a0, b1, a2] + I[b0, a1, a2] - I[a0, a1, a2])
                m[self.inp] = s == (b0 - a0) * (b1 - a1) * (b2 - a2)
        self.memo[key] = m
        return m

    def _idx(self, U_right, U_left):
        V = np.asarray(U_right, float).reshape(-1, 3)[:, None, :] - np.asarray(U_left, float).reshape(-1, 3)[None, :, :]
        k = np.rint((V - self.ulb) / self.ueta).astype(int)
        inside = np.all((k >= 0) & (k < self.usteps), axis=2)
        k = np.clip(k, 0, self.usteps - 1)
        return inside, k[..., 0] + self.usteps[0] * (k[..., 1] + self.usteps[1] * k[..., 2])

    def pairs_ok(self, p_right, d, U_right, U_left):
        """(Checks of a pose, not a step) the pairs zone(p_right)'s controller certifies."""
        inside, idx = self._idx(U_right, U_left)
        return inside & self.mask(self.zone(p_right), d)[idx]

    def in_domain(self, p_right, d):
        return bool(self.mask(self.zone(p_right), d).any())

    def step_pairs_ok(self, p_right, d, U_right, U_left, dt):
        """The pairs of one planning step: certified by the current zone's controller; a right move that may leave
        that zone's box (with its overlap; the tip's drift included) also by the controller of every zone it may
        end in, so the next controller holds d in its certified set."""
        q = self.update(p_right)
        inside, idx = self._idx(U_right, U_left)
        m0 = self.mask(q, d)
        Ur = np.asarray(U_right, float).reshape(-1, 3)
        Pn = np.asarray(p_right, float)[None, :] + dt * Ur
        stay = self._inside(q, Pn, self.wd)
        M = np.broadcast_to(m0, (len(Ur), self.n_u))
        if not stay.all():
            M = M.copy()
            self.stats["crossing_moves"] += int((~stay).sum())
            for i in np.flatnonzero(~stay):
                lo, hi = Pn[i] - self.wd, Pn[i] + self.wd
                zs = {self.zone(np.array([x, y, z])) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                      for z in (lo[2], hi[2])}
                for z in zs:
                    if z != q:
                        M[i] &= self.mask(z, d)
        return inside & np.take_along_axis(M, idx, axis=1)

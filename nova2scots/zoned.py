"""
The relative SCOTS safety controller PER ZONE of the right tip (coop.shaft_zones; user 2026-12-28: "i want u to know the
positions of the shafts and forbid anything where the shafts are too close, rather than forbid anything even if it
could be safe"; "as long as it is pure scots and real time for online runs").

Why zones. The relative controller (relative.py) has the tips' gap d = p_right - p_left as its state. Each shaft runs
from its tip to its own port, so the two shafts' distance depends on where the tips are, not only on d: one chain at a
fixed lean is right in one place and wrong in another (tube_cut: 17 mm apart at one spot, touching at another, same d).

The abstraction. State (z, d): z the zone (a box of coop.shaft_zone_mm, default 20 mm) the right tip is in, d the
relative cell (2.5 mm). Inputs v = u_right - u_left as relative.py. In one 0.1 s step the right tip moves < 2 mm, so z
goes to z or one of its neighbours (which one is not known in the abstraction: any).
    unsafe(z, d)  some pose with the right tip in zone z, both tips in their own arms' certified domains (their own
                  safety controllers keep them there) and right - left in the cell of d has the two instruments' real
                  chains (chains.py: tool, wrist, shaft to the housing end, capsules of the shaft radius) closer than
                  gap_min (tools.threshold + coop.tip_buffer). Branch and bound over the zone box: the gap at a box
                  centre bounds it over the box (Lipschitz: coop.shaft_zone_lip = [both tips moved together, the left
                  tip alone], measured over the domains: at most 0.78 and 1.00; default 1.0 and 1.2), down to boxes of
                  ~1 mm (coop.shaft_zone_hmin, the half diagonal).
    S(z)          SCOTS's maximal safety fixed point of the product:  S(z) = ~unsafe(z) & pre( AND_{z' in N[z]} S(z') ):
                  d stays only if some input's post (relative.py's windows: the move and both arms' disturbance) lies
                  in the sets of z and of every zone the right tip may be in next.
A pair of moves is certified at (z, d) when d is in S(z) and the post of v = u_right - u_left lies in
T(z) = AND_{z' in N[z]} S(z'). Online: a lookup in T of the zone the right tip is in (a few cells around d per step).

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
    def __init__(self, cfg, gap_min, eta, ctrls, off, chains, zone_mm=20.0, lip=(1.0, 1.2), hmin=1.1, threads=8,
                 log=print):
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
        self.zmm = float(zone_mm)
        self.zlo = wlo
        self.zn = np.maximum(1, np.ceil((whi - wlo) / self.zmm - 1e-9).astype(int))
        self.lip, self.hmin, self.threads = tuple(float(x) for x in lip), float(hmin), int(threads)
        self.chains, self.ctrls, self.off = chains, ctrls, off
        h = self._key()
        self.path = CACHE / "controllers" / f"zoned_{h}.npz"
        if self.path.exists():
            z = np.load(self.path, allow_pickle=True)
            self.S = {int(q): z["S"][i] for i, q in enumerate(z["zones"])}
            self.meta = z["meta"].item()
        else:
            self._build()
        self.reach = set(self.S)
        self.T, self.memo = {}, (None, None)
        self.stats = {"zone_switches": 0, "lookups": 0}
        self._zone_now = None
        m = self.meta
        log(f"  zoned relative: {m['zones']} zones of {self.zmm:g} mm (right tip), {m['free_cells_mean']:.0f} free cells "
            f"per zone on average of {self.n_x}; certified (mean) {m['domain_mean']:.0f}; built in {m['seconds']:.0f} s")

    # ------------------------------------------------------------------ build
    def _key(self):
        dom = {a: hashlib.sha1(np.packbits(c.domain).tobytes()).hexdigest()[:12] for a, c in self.ctrls.items()}
        blob = json.dumps([1, relative._key(self.cfg, self.gap_min, self.eta), self.zmm, self.lip, self.hmin,
                           {a: _chain_vec(self.chains, a).tolist() for a in ("right", "left")}, self.chains.r, dom,
                           {a: np.asarray(o, float).tolist() for a, o in self.off.items()},
                           hashlib.sha1(SRC.read_bytes()).hexdigest()], sort_keys=True, default=str)
        return hashlib.sha1(blob.encode()).hexdigest()[:12]

    def zone_box(self, q):
        k = np.array(np.unravel_index(q, tuple(self.zn), order="F"))
        lo = self.zlo + k * self.zmm
        return lo, lo + self.zmm

    def neighbours(self, q):
        k = np.array(np.unravel_index(q, tuple(self.zn), order="F"))
        out = []
        for d in np.stack(np.meshgrid(*[[-1, 0, 1]] * 3, indexing="ij"), -1).reshape(-1, 3):
            j = k + d
            if np.all(j >= 0) and np.all(j < self.zn):
                z = int(j[0] + self.zn[0] * (j[1] + self.zn[1] * j[2]))
                if z in self.reach:
                    out.append(z)
        return out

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
            out = np.empty(self.n_x, np.uint8)
            evals += lib.zone_free(np.ascontiguousarray(lo), np.ascontiguousarray(hi), dlb, self.eta, dst, chR, chL,
                                   *doms["right"], *doms["left"], par, out, self.threads)
            S[q] = out
            free_n.append(int(out.sum()))
        t1 = time.monotonic()
        self.log(f"  zoned relative: unsafe sets in {t1 - t0:.0f} s ({evals / 1e6:.0f} M gap evaluations); "
                 f"fixed point ...")
        nb = {q: self.neighbours(q) for q in reach}
        rounds = 0
        while True:
            rounds += 1
            removed = 0
            for q in reach:
                T = S[nb[q][0]].copy()
                for z in nb[q][1:]:
                    np.bitwise_and(T, S[z], out=T)
                removed += lib.pre_step(T, S[q], dst, self.win, len(self.win), self.threads)
            if removed == 0:
                break
        dom_n = [int(S[q].sum()) for q in reach]
        self.S = {q: np.packbits(S[q]) for q in reach}
        self.meta = {"zones": len(reach), "rounds": rounds, "seconds": round(time.monotonic() - t0, 1),
                     "unsafe_seconds": round(t1 - t0, 1), "evals": int(evals), "free_cells_mean": float(np.mean(free_n)),
                     "domain_mean": float(np.mean(dom_n)), "domain_min": int(min(dom_n)), "gap_min": thr,
                     "zone_mm": self.zmm, "lip": self.lip, "hmin": self.hmin}
        self.path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(self.path, zones=np.array(reach), S=np.stack([self.S[q] for q in reach]),
                            meta=np.array(self.meta, dtype=object))
        self.log(f"  zoned relative: fixed point in {rounds} rounds; {self.meta['domain_mean']:.0f} certified cells per "
                 f"zone on average (min {self.meta['domain_min']}); {self.meta['seconds']:.0f} s")

    def union_domain(self):
        """(n_x,) bool: the cells some zone certifies (for the reach tables' avoid sets: ranking, not safety)."""
        u = None
        for s in self.S.values():
            u = s.copy() if u is None else np.bitwise_or(u, s, out=u)
        return np.unpackbits(u, count=self.n_x).astype(bool)

    # ------------------------------------------------------------------ online
    def zone(self, p_right):
        k = np.floor((np.asarray(p_right, float) - self.zlo) / self.zmm).astype(int)
        k = np.clip(k, 0, self.zn - 1)
        q = int(k[0] + self.zn[0] * (k[1] + self.zn[1] * k[2]))
        if q != self._zone_now:
            if self._zone_now is not None:
                self.stats["zone_switches"] += 1
            self._zone_now = q
        return q

    def _T(self, q):
        if q not in self.T:
            nb = self.neighbours(q) if q in self.reach else []
            if not nb:
                self.T[q] = np.zeros_like(next(iter(self.S.values())))
            else:
                t = self.S[nb[0]].copy()
                for z in nb[1:]:
                    np.bitwise_and(t, self.S[z], out=t)
                self.T[q] = t
        return self.T[q]

    def cell(self, d):
        k = np.floor((np.asarray(d, float) - self.lb) / self.eta + 0.5).astype(int)
        return None if (np.any(k < 0) or np.any(k >= self.steps)) else k

    def allowed_at(self, p_right, d):
        """Boolean (n_u,): the inputs v = u_right - u_left certified at (zone of p_right, cell of d)."""
        q = self.zone(p_right)
        k = self.cell(d)
        key = (q, None if k is None else tuple(k))
        if self.memo[0] == key:
            return self.memo[1]
        self.stats["lookups"] += 1
        m = np.zeros(self.n_u, bool)
        if k is not None and q in self.reach:
            flat = int(k[0] + self.steps[0] * (k[1] + self.steps[1] * k[2]))
            if (self.S[q][flat >> 3] >> (7 - (flat & 7))) & 1:
                T = self._T(q)
                o0, o1 = int(self.win[:, 0::2].min()), int(self.win[:, 1::2].max())
                r = np.arange(o0, o1 + 1)
                ii, jj, kk = np.meshgrid(k[0] + r, k[1] + r, k[2] + r, indexing="ij")
                inside = (ii >= 0) & (jj >= 0) & (kk >= 0) & (ii < self.steps[0]) & (jj < self.steps[1]) & \
                         (kk < self.steps[2])
                fl = np.where(inside, ii + self.steps[0] * (jj + self.steps[1] * kk), 0)
                B = np.where(inside, (T[fl >> 3] >> (7 - (fl & 7))) & 1, 0).astype(np.int32)
                I = _integral(B)
                w = self.win - o0
                a0, b0, a1, b1, a2, b2 = (w[:, i] for i in range(6))
                b0, b1, b2 = b0 + 1, b1 + 1, b2 + 1
                s = (I[b0, b1, b2] - I[a0, b1, b2] - I[b0, a1, b2] - I[b0, b1, a2]
                     + I[a0, a1, b2] + I[a0, b1, a2] + I[b0, a1, a2] - I[a0, a1, a2])
                m[self.inp] = s == (b0 - a0) * (b1 - a1) * (b2 - a2)
        self.memo = (key, m)
        return m

    def in_domain(self, p_right, d):
        return bool(self.allowed_at(p_right, d).any())

    def pairs_ok(self, p_right, d, U_right, U_left):
        """Boolean (len(U_right), len(U_left)): is the pair certified with the right tip at p_right and gap d."""
        m = self.allowed_at(p_right, d)
        V = np.asarray(U_right, float).reshape(-1, 3)[:, None, :] - np.asarray(U_left, float).reshape(-1, 3)[None, :, :]
        k = np.rint((V - self.ulb) / self.ueta).astype(int)
        inside = np.all((k >= 0) & (k < self.usteps), axis=2)
        k = np.clip(k, 0, self.usteps - 1)
        idx = k[..., 0] + self.usteps[0] * (k[..., 1] + self.usteps[1] * k[..., 2])
        return inside & m[idx]

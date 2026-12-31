"""
SCOTS with memory (user 2026-12-30: joint acceleration <= 360 deg/s^2 within every 20 ms command, "remember it is
important to stay online realtime"; stops may take 0.4 s / ~2 mm: "yes").

Memoryless SCOTS may follow +v with -v, and the whole change lands in one 20 ms stream command. Here the state is
(tip cell, last certified tip velocity vp) and the next velocity v differs from vp by at most one input step per axis.
The runtime ramps the streamed velocity linearly from vp to v over the N = delta * stream_hz commands of the step, so
the abstraction's post is

    x+ = x + delta * (vp + (N + 1) / (2 N) * (v - vp)) + delta * w,   |w_i| <= w_max,   and vp+ = v

(exact for the ramp: the k-th command streams vp + k / N (v - vp)). A joint's speed changes per command by at most
sum_i |v_i - vp_i| B_ij / N (B: the joint table of jointspec.py, deg/mm, max over the cell), so the per-command
acceleration is sum_i |v_i - vp_i| B_ij / delta; it must be <= plan_margin * max_acc_command_deg_s2, minus the
pivot's sideways correction's share (it changes by at most one of ITS input steps per axis per step, ramped too).
The speed bound of jointspec.py (|q_dot| <= plan_margin * max_vel) stays an admissibility condition of v.

The maximal safe set Z(x, vp) is computed offline (numpy, box prefix sums; ~6 min per arm on this PC). Online, the
runtime looks up the certified next velocities at (cell of the predicted tip, vp): 27 box checks (< 1 ms).

Stops (supervisor HOLD / backup, two-arm gate): the arm brakes through certified inputs toward 0 (one step per axis
per 0.1 s: from 10 mm/s in 0.4 s, ~2 mm); outside the certificate it brakes the same way, uncertified.

    mem = memspec.load_or_synthesize(cfg, arm, problem)     # MemController (cached in results/cache/memspec)
    mem.safe_inputs(p, vp)                                   # (k, 3) certified next tip velocities
    lat = memspec.lateral(cfg)                               # MemController of the pivot's sideways offset (2D)

Config: joint_limits.memory: true, joint_limits.max_acc_command_deg_s2 (per 20 ms command).
"""

import itertools
import time

import numpy as np

from .config import ROOT

CACHE = ROOT / "results" / "cache" / "memspec"
VERSION = 1


def enabled(cfg):
    jl = cfg.get("joint_limits") or {}
    return bool(jl) and bool(jl.get("memory", False))


def n_commands(cfg):
    return max(1, int(round(float(cfg.timing.delta) * float(cfg.timing.stream_hz))))


def ramp_fraction(cfg):
    """Share of (v - vp) the ramp covers over one step: (N + 1) / (2 N)."""
    n = n_commands(cfg)
    return (n + 1) / (2.0 * n)


def acc_change(cfg):
    """Largest joint-speed change per step (deg/s) so that the ramped per-command acceleration stays in the limit."""
    jl = cfg.joint_limits
    return float(jl.get("plan_margin", 1.0)) * float(jl.max_acc_command_deg_s2) * float(cfg.timing.delta)


def ramp(v_from, v_to, k, n):
    """The velocity streamed at the k-th command (1..n) of a step ramping v_from -> v_to."""
    return v_from + min(k, n) / n * (v_to - v_from)


def brake(v, step):
    """One input step per axis toward 0 (the uncertified brake, outside the certificate)."""
    v = np.asarray(v, float)
    return v - np.clip(v, -step, step)


def _pairs(U, usteps, delta, frac, rr, eta):
    """(j, jp, pattern, lo, hi): next input j from last input jp (one step per axis at most); pattern = which axes
    change (bit mask); lo / hi = covered cell offsets of the post box per axis."""
    d = len(usteps)
    ku = np.stack(np.unravel_index(np.arange(len(U)), usteps, order="F"), 1)
    out = []
    for j in range(len(U)):
        for o in itertools.product((-1, 0, 1), repeat=d):
            o = np.array(o)
            kp = ku[j] - o
            if np.any(kp < 0) or np.any(kp >= usteps):
                continue
            jp = int(np.ravel_multi_index(kp, usteps, order="F"))
            disp = delta * (U[jp] + frac * (U[j] - U[jp]))
            lo = np.floor((disp - rr) / eta + 0.5).astype(int)
            hi = np.floor((disp + rr) / eta + 0.5).astype(int)
            out.append((j, jp, int(np.abs(o) @ (1 << np.arange(d))), lo, hi))
    return out


def _box_count(Sp, lo, hi, a0, a1):
    d = len(lo)
    total = 0
    for corner in itertools.product((0, 1), repeat=d):
        sl = tuple(slice(a0[i] + lo[i], a1[i] + lo[i] + 1) if c == 0 else slice(a0[i] + hi[i] + 1, a1[i] + hi[i] + 2)
                   for i, c in enumerate(corner))
        total = total + (-1) ** (d - sum(corner)) * Sp[sl]
    return total


def fixed_point(n, nu, pairs, okv, acc, safe0, log=print, max_iter=500, what=""):
    """Maximal safe set Z[vp][cell grid] of the memory abstraction. okv[j] (grid): v_j admissible in the cell; acc[p]
    (grid, or None): a change of pattern p allowed in the cell; safe0 (grid): not an obstacle."""
    n = np.asarray(n, int)
    d = len(n)
    Z = np.stack([safe0] * nu)
    t = time.time()
    for it in range(1, max_iter + 1):
        Sp = np.zeros((nu,) + tuple(n + 1), np.int32)
        cs = Z.astype(np.int32)
        for ax in range(1, d + 1):
            cs = cs.cumsum(ax)
        Sp[(slice(None),) + (slice(1, None),) * d] = cs
        del cs
        Zn = np.zeros_like(Z)
        for j, jp, p, lo, hi in pairs:
            a0, a1 = np.maximum(0, -lo), np.minimum(n - 1, n - 1 - hi)
            if np.any(a1 < a0):
                continue
            sl = tuple(slice(a0[i], a1[i] + 1) for i in range(d))
            ok = (_box_count(Sp[j], lo, hi, a0, a1) == int(np.prod(hi - lo + 1))) & okv[j][sl] & Z[jp][sl]
            if acc is not None:
                ok &= acc[p][sl]
            Zn[jp][sl] |= ok
        if np.array_equal(Zn, Z):
            log(f"  {what}memory SCOTS: {it} iterations, {time.time() - t:.0f} s")
            return Z
        Z = Zn
    raise RuntimeError("memory safety fixed point did not converge")


class MemController:
    """Certified next velocities at (cell, last velocity). Grid: lb + k * eta (k = 0..n-1 per axis)."""

    def __init__(self, lb, eta, n, inputs, usteps, Z, okv, acc, pairs, ueta):
        self.lb, self.eta = np.asarray(lb, float), np.asarray(eta, float)
        self.n, self.inputs, self.usteps = np.asarray(n, int), np.asarray(inputs, float), np.asarray(usteps, int)
        self.Z, self.okv, self.acc, self.ueta = Z, okv, acc, float(ueta)
        self.ulb = self.inputs.min(axis=0)
        self.next = {}
        for j, jp, p, lo, hi in pairs:
            self.next.setdefault(jp, []).append((j, p, lo, hi))

    def k(self, p):
        p = np.asarray(p, float)
        if not np.all(np.isfinite(p)):
            return None
        k = np.floor((p - self.lb) / self.eta + 0.5).astype(int)
        return None if np.any(k < 0) or np.any(k >= self.n) else k

    def j(self, v):
        """Input index of v (rounded to the input grid), or None off the grid."""
        v = np.zeros(len(self.usteps)) if v is None else np.asarray(v, float)
        ku = np.round((v - self.ulb) / self.ueta).astype(int)
        if np.any(ku < 0) or np.any(ku >= self.usteps):
            return None
        return int(np.ravel_multi_index(ku, self.usteps, order="F"))

    def in_domain(self, p, vp):
        k, jp = self.k(p), self.j(vp)
        return k is not None and jp is not None and bool(self.Z[jp][tuple(k)])

    def safe_inputs(self, p, vp):
        k, jp = self.k(p), self.j(vp)
        if k is None or jp is None or not self.Z[jp][tuple(k)]:
            return np.empty((0, len(self.usteps)))
        kt = tuple(k)
        out = []
        for j, pat, lo, hi in self.next[jp]:
            a, b = k + lo, k + hi
            if np.any(a < 0) or np.any(b >= self.n) or not self.okv[j][kt] or (self.acc is not None and not self.acc[pat][kt]):
                continue
            if self.Z[j][tuple(slice(a[i], b[i] + 1) for i in range(len(k)))].all():
                out.append(j)
        return self.inputs[out]


class View:
    """A MemController seen as the runtime's SafetyController (safe_inputs(p), in_domain(p), inputs, cell, ...): the
    last velocity comes from the arm state (state.u_last)."""

    def __init__(self, mem, ctrl, state):
        self.mem, self.base, self.state = mem, ctrl, state
        self.inputs = ctrl.inputs

    def safe_inputs(self, p):
        return self.mem.safe_inputs(p, self.state.u_last)

    def in_domain(self, p):
        return self.mem.in_domain(p, self.state.u_last)

    def __getattr__(self, name):                 # cell, center, lb, eta, ... of the memoryless controller
        return getattr(self.base, name)


def _grid(flat, n):
    return np.asarray(flat).reshape(tuple(n), order="F")


def _cache_path(cfg, what):
    from .controller import config_hash
    import hashlib
    h = hashlib.sha1(f"{config_hash(cfg)}|{cfg.timing.stream_hz}|{VERSION}".encode()).hexdigest()[:16]
    return CACHE / f"{what}_{h}.npz"


def _save(path, **arrays):
    path.parent.mkdir(parents=True, exist_ok=True)
    packed = {k: (np.packbits(v.ravel()) if v.dtype == bool else v) for k, v in arrays.items()}
    shapes = {k + "_shape": np.array(v.shape) for k, v in arrays.items() if v.dtype == bool}
    np.savez_compressed(path, **packed, **shapes, version=VERSION)


def _load(path, names):
    with np.load(path) as d:
        if int(d["version"]) != VERSION:
            return None
        out = {}
        for k in names:
            shape = tuple(d[k + "_shape"])
            out[k] = np.unpackbits(d[k], count=int(np.prod(shape))).astype(bool).reshape(shape)
        return out


def load_or_synthesize(cfg, arm, problem=None, log=print):
    """The tip's memory controller of one arm (problem: its synthesis.Problem with the joint limits)."""
    from . import jointspec, synthesis
    if problem is None:
        problem = synthesis.Problem(cfg, arm).with_joint_limits(log)
    n = np.asarray(problem.steps, int)
    U = problem.inputs().astype(float)
    eta = float(problem.eta[0])
    rr = eta / 2.0 + problem.delta * problem.w_max
    pairs = _pairs(U, problem.usteps, problem.delta, ramp_fraction(cfg), rr, eta)
    path = _cache_path(cfg, arm)
    got = _load(path, ("Z", "okv", "acc")) if path.exists() else None
    if got is None:
        log(f"  {arm}: memory SCOTS (state: cell + last tip velocity; {problem.n_x} x {len(U)} states) ...")
        x = problem.centers().astype(float)
        avoid = np.zeros(problem.n_x, bool)
        for b in problem.world.avoid:
            avoid |= np.all((x >= b.lo) & (x <= b.hi), axis=1)
        if problem.joint_avoid is not None:
            avoid |= problem.joint_avoid
        cap = np.full(problem.n_x, float(problem.world.free_cap))
        for zone in reversed(problem.world.zones):
            cap = np.where(np.all((x >= zone.box.lo) & (x <= zone.box.hi), axis=1), float(zone.cap), cap)
        speed = np.max(np.abs(U), axis=1)
        jm = problem.joint_mask if problem.joint_mask is not None else np.ones((problem.n_x, len(U)), bool)
        okv = np.stack([_grid(jm[:, j] & ~(speed[j] > cap + 0.5) & ~avoid, n) for j in range(len(U))])
        B, _, LB, _ = jointspec.tables(cfg, problem, log)
        budget = acc_change(cfg) - (float(cfg.rcm.lateral.eta_u) * np.asarray(LB, float) if problem.rcm is not None else 0.0)
        ueta = float(problem.ueta[0])
        B = np.asarray(B, float)
        acc = np.stack([_grid(np.all(np.einsum("xij,i->xj", B, np.array([(m >> i) & 1 for i in range(3)], float) * ueta)
                                     <= budget + 1e-9, axis=1), n)
                        for m in range(8)])                    # m: bit i set = axis i changes by one step
        Z = fixed_point(n, len(U), pairs, okv, acc, _grid(~avoid, n), log, what=f"{arm}: ")
        _save(path, Z=Z, okv=okv, acc=acc)
    else:
        Z, okv, acc = got["Z"], got["okv"], got["acc"]
    zero = int(np.ravel_multi_index((np.asarray(problem.usteps) - 1) // 2, problem.usteps, order="F"))
    log(f"  {arm}: memory SCOTS, {int(Z[zero].sum())} cells certified from rest of {problem.n_x}")
    return MemController(problem.lb, problem.eta, n, U, problem.usteps, Z, okv, acc, pairs, problem.ueta[0])


def lateral(cfg, log=print):
    """Memory controller of the pivot's sideways offset l (rcm.Lateral's grid and inputs, ramped the same way)."""
    from .rcm import Lateral
    L = Lateral(cfg)
    n = np.array([L.n, L.n])
    usteps = np.array([int(round(2 * L.u_max / L.eta_u)) + 1] * 2)
    rr = L.eta / 2.0 + L.delta * L.w_max
    pairs = _pairs(L.inputs, usteps, L.delta, ramp_fraction(cfg), rr, L.eta)
    safe0 = _grid(L.inside, n)
    okv = np.stack([safe0] * len(L.inputs))
    path = _cache_path(cfg, "lateral")
    got = _load(path, ("Z",)) if path.exists() else None
    if got is None:
        Z = fixed_point(n, len(L.inputs), pairs, okv, None, safe0, log, what="lateral: ")
        _save(path, Z=Z)
    else:
        Z = got["Z"]
    return MemController(-L.k * L.eta * np.ones(2), L.eta * np.ones(2), n, L.inputs, usteps, Z, okv, None, pairs, L.eta_u)

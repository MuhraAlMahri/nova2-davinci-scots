"""
SCOTS-style safety synthesis with pFaces (gb_fp kernel), plus an independent numpy implementation.

    ctrl, info = load_or_synthesize(cfg, "right")    # cached in results/cache/controllers/right_<config hash>.npz

Copied from rob8501_safe_teleop/safe_teleop/synthesis.py (this group, 2026-11); added: load_or_synthesize
(cache keyed by the config hash; backend pFaces when installed, else numpy; both are compared when pFaces runs).

Abstraction (per arm, arm base frame, mm):
    state  p in R^3 on a uniform grid (eta_x), domain = workspace box
    input  u in {-u_max, ..., u_max}^3 (eta_u), held for one sampling period delta
    post   p+ = p + delta*u,  growth bound r+ = r + delta*w_max  (p_dot = u + w, |w_i| <= w_max)
    spec   safety: stay in the domain and out of every inflated keep-out (pFaces "obstacles")
    zones  (cell, u) pairs whose |u|_inf exceeds the cell's speed cap are made non-admissible by
           the after-OARS callback (successor moved out of the domain)

pFaces details this module relies on (see README, "Synthesis"):
  * safe set = the whole domain. gb_fp's safety update does not intersect with the safe set, so
    excluded regions must be obstacles (avoid cells are excluded permanently).
  * kernel gb_fp.cmem: memory-efficient (1 flags byte per (x,u)) and its fixed-point check
    (synthesize_x) notices cells leaving the set; the .gpu/.gmem variants only notice cells entering.
  * data = "raw": the bits/bdd exports use flags bit 0, which is not the controller in safety mode.
    A pair (x,u) is in the controller when (flags & 0x80) and not (flags & 0x04).
"""

import os
import re
import subprocess
import time
from pathlib import Path

import numpy as np

from . import rcm as rcm_mod
from .config import ROOT, validate
from .geometry import build_arm_world

PFACES = Path(os.environ.get("PFACES", Path.home() / "pFaces-1.4-Ubuntu22.04" / "bin" / "pfaces"))
KERNEL = ROOT / "pfaces" / "gb_fp"
VARIANT = "gb_fp.cmem"
CACHE = ROOT / "results" / "cache"
OUT_DIR = CACHE / "synthesis"


def grid_steps(lo, hi, eta):
    """Cells per axis for centres lb, lb + eta, ... <= hi (float64, tolerant of rounding in hi - lo)."""
    return (np.floor((np.asarray(hi, float) - np.asarray(lo, float)) / float(eta) + 1e-6) + 1).astype(int)


class Problem:
    """Grid, inputs, obstacles and zones of one arm's abstraction (float32, as in pFaces)."""

    def __init__(self, cfg, arm):
        validate(cfg)                                       # e.g. d_max too close to the sponge bottom
        self.cfg, self.arm = cfg, arm
        self.world = build_arm_world(cfg, arm)
        g = cfg.grid
        self.delta = float(cfg.timing.delta)
        self.w_max = float(cfg.model.w_max)
        lo, hi = self.world.workspace.lo.astype(float), self.world.workspace.hi.astype(float)
        # remote centre of motion (rcm.py): the pivot of this arm (its reach keep-outs come from build_arm_world)
        self.rcm = rcm_mod.for_arm(cfg, arm) if rcm_mod.enabled(cfg) else None
        self.lb = lo.astype(np.float32)
        self.eta = np.full(3, g.eta_x, np.float32)
        self.steps = grid_steps(lo, hi, g.eta_x)
        # ub a hair (eta/1000) past the last cell centre: with a non-round arm offset (registered bases) the float32
        # width (ub - lb) / eta could land just below an integer, and pFaces (parsing the printed bounds) and numpy
        # would count different grids (2026-11-13: 37.999992 -> 38 vs 39 cells)
        self.ub = (lo + (self.steps - 1) * float(g.eta_x) + float(g.eta_x) * 1e-3).astype(np.float32)
        self.ulb = np.full(3, -g.u_max, np.float32)
        self.uub = np.full(3, g.u_max, np.float32)
        self.ueta = np.full(3, g.eta_u, np.float32)
        self.usteps = (np.floor((self.uub - self.ulb) / self.ueta) + 1).astype(int)
        self.n_x, self.n_u = int(np.prod(self.steps)), int(np.prod(self.usteps))
        self.lit = "f"            # suffix of the constants written into the kernel code ("" = double literals)
        self.joint_mask = self.joint_avoid = None            # joint limits in the spec (jointspec.py), set by
        self.joint_info = {}                                 # with_joint_limits()

    def with_joint_limits(self, log=print):
        """joint_limits (user 2026-12-30) in this abstraction: inputs over the joint-speed bound are not admissible in
        a cell, cells without singularity-safe IK are keep-outs (nova2scots/jointspec.py)."""
        from . import jointspec
        if jointspec.enabled(self.cfg):
            self.joint_mask, self.joint_avoid, self.joint_info = jointspec.masks(self.cfg, self, log)
        return self

    def centers(self):
        """Cell centres in flat order (dimension 0 fastest), float32."""
        k = np.stack(np.unravel_index(np.arange(self.n_x), self.steps, order="F"), axis=1)
        return (self.lb + k.astype(np.float32) * self.eta).astype(np.float32)

    def inputs(self):
        k = np.stack(np.unravel_index(np.arange(self.n_u), self.usteps, order="F"), axis=1)
        return (self.ulb + k.astype(np.float32) * self.ueta).astype(np.float32)

    # ---- pFaces files
    def zones_header(self, speed_3d=None):
        """speed_3d (reach specs): inputs faster than this at the tip (3D norm, mm/s) are not admissible either."""
        lines = ["// generated by nova2scots.synthesis: speed zones as input restrictions",
                 "void post_ODE(concrete_t* xx, concrete_t* rr, const concrete_t* x, const concrete_t* r, const concrete_t* u) {",
                 "  concrete_t s = fmax(fabs(u[0]), fmax(fabs(u[1]), fabs(u[2])));",
                 f"  concrete_t cap = {self.world.free_cap:.6f}{self.lit};"]
        for zone in reversed(self.world.zones):                   # strictest last, so it wins
            lo, hi = zone.box.lo.astype(np.float32), zone.box.hi.astype(np.float32)
            L = self.lit
            cond = " && ".join(f"x[{i}] >= {lo[i]:.6f}{L} && x[{i}] <= {hi[i]:.6f}{L}" for i in range(3))
            lines.append(f"  if ({cond}) cap = {zone.cap:.6f}{L};   // {zone.box.name}")
        lines += [f"  if (s > cap + 0.5{self.lit}) {{ xx[0] = 1.0e9{self.lit}; }}   // not admissible here"]
        if speed_3d is not None:                                  # the planner's tip-speed cap, in the specification
            lines += [f"  if (u[0]*u[0] + u[1]*u[1] + u[2]*u[2] > {float(speed_3d) ** 2 + 1.0:.6f}{self.lit}) {{ xx[0] = 1.0e9{self.lit}; }}"
                      "   // faster than the tip-speed cap"]
        lines += ["}", ""]
        return "\n".join(lines)

    def cfg_text(self, header_path, project):
        f = lambda v: ",".join(f"{x:.6f}" for x in v)                         # noqa: E731
        dt, w, L = self.delta, self.w_max, self.lit
        obstacles = "\n".join(f'\tob{i + 1}{{type="rectangle"; h="{b.as_pfaces()}";}}   # {b.name}'
                              for i, b in enumerate(self.world.avoid))
        return f'''# generated by nova2scots.synthesis for the {self.arm} arm (arm base frame, mm)
project_name = "{project}";
synthesis_pack = "off";
extra_include_file = "{header_path}";
after_oars_callback = "true";
data = "raw";
save_transitions = "false";
save_controller = "true";
implement = "no";
samplingperiod = "{dt:.6f}";
states{{ dim = "3"; eta = "{f(self.eta)}"; lb = "{f(self.lb)}"; ub = "{f(self.ub)}"; err = "0,0,0"; }}
inputs{{ dim = "3"; eta = "{f(self.ueta)}"; lb = "{f(self.ulb)}"; ub = "{f(self.uub)}"; err = "0,0,0"; }}
post{{ useode = "false"; xx1 = "x[0] + {dt:.6f}{L}*u[0]"; xx2 = "x[1] + {dt:.6f}{L}*u[1]"; xx3 = "x[2] + {dt:.6f}{L}*u[2]"; }}
growth{{ useode = "false"; maxposts = "64"; rr1 = "r[0] + {dt * w:.6f}{L}"; rr2 = "r[1] + {dt * w:.6f}{L}"; rr3 = "r[2] + {dt * w:.6f}{L}"; }}
safe{{ count="1"; s1{{type="rectangle"; h="{{{self.lb[0]:.6f},{self.ub[0]:.6f}}},{{{self.lb[1]:.6f},{self.ub[1]:.6f}}},{{{self.lb[2]:.6f},{self.ub[2]:.6f}}}";}} }}
obstacles{{ count="{len(self.world.avoid)}";
{obstacles}
}}
'''


def read_raw(path):
    """pFaces raw data file -> (metadata dict, flags uint8 array of shape (n_x, n_u))."""
    data = Path(path).read_bytes()
    end = data.index(b"[/METADATA]") + len(b"[/METADATA]\n")
    text = data[:end].decode(errors="replace")
    meta = dict(re.findall(r"^([\w-]+)=(.*)$", text, flags=re.M))
    n_x, n_u = int(meta["x-width"]), int(meta["u-width"])
    bag = int(meta["xu-bag-size"])
    payload = np.frombuffer(data, dtype=np.uint8, offset=end)
    if payload.size != n_x * n_u * bag:
        raise ValueError(f"{path}: payload {payload.size} bytes, expected {n_x}*{n_u}*{bag}")
    flags = payload.reshape(n_x, n_u, bag)[:, :, bag - 1]             # flags is the last byte of a bag
    return meta, flags


def controller_from_flags(flags):
    """(allowed[x,u], domain[x]) from gb_fp safety flags."""
    allowed = (flags & 0x80).astype(bool) & ~(flags & 0x04).astype(bool)
    return allowed, allowed.any(axis=1)


def reference_synthesis(problem, max_iter=500, history=False):
    """The same abstraction and maximal safety fixed point, in numpy (float32 like pFaces).

    Returns (allowed[x,u], domain[x], iterations, admissible[x,u]) where admissible = the post box
    is inside the domain and the input respects the cell's zone cap. With history=True a 5th value
    gives, per cell, the iteration at which it left the safe set (0 = obstacle, -1 = never).
    (problem.dtype, default float32, selects the arithmetic.)"""
    F = getattr(problem, "dtype", np.float32)
    x = problem.centers().astype(F)
    u = problem.inputs().astype(F)
    lb, ub, eta = problem.lb.astype(F), problem.ub.astype(F), problem.eta.astype(F)
    if F is not np.float32:                      # recompute the grid in this precision
        k = np.stack(np.unravel_index(np.arange(problem.n_x), problem.steps, order="F"), axis=1)
        x = lb + k.astype(F) * eta
        ku = np.stack(np.unravel_index(np.arange(problem.n_u), problem.usteps, order="F"), axis=1)
        u = problem.ulb.astype(F) + ku.astype(F) * problem.ueta.astype(F)
    dt = F(problem.delta)
    rr = F(eta[0] / F(2.0)) + F(problem.delta * problem.w_max)
    half = eta / F(2.0)
    avoid = np.zeros(problem.n_x, bool)
    for b in problem.world.avoid:
        lo, hi = b.lo.astype(F), b.hi.astype(F)
        avoid |= np.all((x >= lo) & (x <= hi), axis=1)
    if getattr(problem, "joint_avoid", None) is not None:          # (jointspec: no singularity-safe IK)
        avoid |= problem.joint_avoid
    jmask = getattr(problem, "joint_mask", None)                    # (jointspec: joint speeds over the bound)
    cap = np.full(problem.n_x, F(problem.world.free_cap), F)
    for zone in reversed(problem.world.zones):
        lo, hi = zone.box.lo.astype(F), zone.box.hi.astype(F)
        cap = np.where(np.all((x >= lo) & (x <= hi), axis=1), F(zone.cap), cap)
    speed = np.max(np.abs(u), axis=1)
    steps = problem.steps
    # Post boxes per (x, u): symbolic lower / upper cell per axis, or inadmissible.
    sym_lo = np.empty((problem.n_u, problem.n_x, 3), np.int64)
    sym_hi = np.empty_like(sym_lo)
    admissible = np.empty((problem.n_u, problem.n_x), bool)
    for j in range(problem.n_u):
        xx = (x + dt * u[j]).astype(F)
        plo, phi = (xx - rr).astype(F), (xx + rr).astype(F)
        inside = np.all((plo >= lb) & (plo <= ub) & (phi >= lb) & (phi <= ub), axis=1)
        admissible[j] = inside & ~(speed[j] > cap + F(0.5)) & ~avoid
        if jmask is not None:
            admissible[j] &= jmask[:, j]
        sym_lo[j] = np.floor(((plo - lb) + half) / eta).astype(np.int64)
        sym_hi[j] = np.floor(((phi - lb) + half) / eta).astype(np.int64)
    sym_lo, sym_hi = np.clip(sym_lo, 0, steps - 1), np.clip(sym_hi, 0, steps - 1)
    Z = ~avoid
    removed_at = np.where(avoid, 0, -1)
    for iteration in range(1, max_iter + 1):
        grid = Z.reshape(steps, order="F").astype(np.int32)
        S = np.zeros(tuple(steps + 1), np.int32)                  # 3D prefix sums
        S[1:, 1:, 1:] = grid.cumsum(0).cumsum(1).cumsum(2)
        allowed = np.empty((problem.n_x, problem.n_u), bool)
        for j in range(problem.n_u):
            a, b = sym_lo[j], sym_hi[j] + 1
            count = (S[b[:, 0], b[:, 1], b[:, 2]] - S[a[:, 0], b[:, 1], b[:, 2]] - S[b[:, 0], a[:, 1], b[:, 2]]
                     - S[b[:, 0], b[:, 1], a[:, 2]] + S[a[:, 0], a[:, 1], b[:, 2]] + S[a[:, 0], b[:, 1], a[:, 2]]
                     + S[b[:, 0], a[:, 1], a[:, 2]] - S[a[:, 0], a[:, 1], a[:, 2]])
            volume = np.prod(b - a, axis=1)
            allowed[:, j] = admissible[j] & (count == volume)
        Z_new = allowed.any(axis=1)
        if np.array_equal(Z_new, Z):
            out = (allowed, Z, iteration, admissible.T)
            return out + (removed_at,) if history else out
        removed_at = np.where(Z & ~Z_new, iteration, removed_at)
        Z = Z_new
    raise RuntimeError("safety fixed point did not converge")


def pfaces_available():
    return PFACES.exists() and os.access(PFACES, os.X_OK)


def load_or_synthesize(cfg, arm, backend="auto", log=print):
    """The safety controller of one arm for the current config: from the cache, or synthesized now.
    backend: "auto" (pFaces if installed, else numpy), "pfaces" or "numpy". Returns (controller, info)."""
    from .controller import SafetyController, config_hash
    h = config_hash(cfg)
    path = CACHE / "controllers" / f"{arm}_{h}.npz"           # one file per config: e.g. normal and --first-run coexist
    if path.exists():
        ctrl = SafetyController.load(path)
        if ctrl.meta.get("config_hash") == h:
            return ctrl, {"source": f"cache ({ctrl.meta.get('backend', '?')})", "seconds": 0.0}
    if backend == "auto":
        backend = "pfaces" if pfaces_available() else "numpy"
    from . import jointspec
    if jointspec.enabled(cfg) and backend == "pfaces":
        # the joint-speed mask is a (cell, input) table the pFaces kernel does not take (yet): numpy, the same fixed point
        log("  joint limits in the specification: numpy synthesis (the pFaces kernel has no joint table)")
        backend = "numpy"
    # ONE specification for both arms (run_pfaces_common), each arm's controller = its robot-id slice; both are saved
    # by this one call, so the other arm then comes from the cache. Each slice is checked against the numpy
    # reference synthesis of that arm alone, as before.
    arms = REACH_ARMS if backend == "pfaces" else (arm,)
    problems = {a: Problem(cfg, a).with_joint_limits(log) for a in arms}
    out = {}
    start = time.monotonic()
    slices, seconds = run_pfaces_common(problems) if backend == "pfaces" else ({}, 0.0)
    for a in arms:
        problem = problems[a]
        log(f"  {a}: safety controller ({backend}{', common specification of both arms' if backend == 'pfaces' else ''}; "
            f"{problem.n_x} cells x {problem.n_u} inputs) ...")
        t0 = time.monotonic()
        ref_allowed, ref_domain, iterations, _ = reference_synthesis(problem)
        info = {"numpy_iterations": iterations, "numpy_seconds": time.monotonic() - t0}
        allowed = ref_allowed
        if backend == "pfaces":
            allowed = slices[a]
            info.update(pfaces_seconds=seconds, pfaces_equals_numpy=bool(np.array_equal(allowed, ref_allowed)))
            if not info["pfaces_equals_numpy"]:
                raise RuntimeError(f"{a}: pFaces and numpy controllers differ ({int((allowed != ref_allowed).sum())} pairs)")
        ctrl = SafetyController.from_problem(problem, allowed)
        ctrl.meta["backend"] = backend
        ctrl.save(CACHE / "controllers" / f"{a}_{h}.npz")
        info.update(problem.joint_info)
        info.update(source=f"synthesized ({backend})", seconds=time.monotonic() - start,
                    domain_cells=int(ctrl.domain.sum()), cells=problem.n_x)
        out[a] = (ctrl, info)
    return out[arm]


def run_pfaces_common(problems, out_dir=OUT_DIR):
    """The COMMON safety specification of both arms through pFaces (common_reach_spec(safety=True)): one file, one
    run. Returns ({arm: allowed[x, u]}, seconds): each arm's controller is its robot-id slice of the result."""
    out = Path(out_dir) / "safety_common"
    out.mkdir(parents=True, exist_ok=True)
    header = out / "zones.h"
    header.write_text(common_zones_header(problems))
    project = "safety_common"
    (out / f"{project}.cfg").write_text(common_reach_spec(problems, {}, header, project, safety=True))
    raw = out / f"{project}.raw"
    raw.unlink(missing_ok=True)
    start = time.monotonic()
    result = subprocess.run([str(PFACES), "-G", "-d", "1", "-k", f"{VARIANT}@{KERNEL}", "-cfg", f"{project}.cfg", "-p"],
                            cwd=out, capture_output=True, text=True, timeout=3600)
    seconds = time.monotonic() - start
    (out / "pfaces.log").write_text(result.stdout + result.stderr)
    if result.returncode != 0 or not raw.exists():
        tail = "\n".join((result.stdout + result.stderr).splitlines()[-15:])
        raise RuntimeError(f"pFaces failed for the common safety specification (log {out / 'pfaces.log'}):\n{tail}")
    _, flags = read_raw(raw)
    raw.unlink()                                                        # large; the npz files keep the result
    n3 = problems[REACH_ARMS[0]].n_x
    if flags.shape[0] != 2 * n3:
        raise RuntimeError(f"common safety spec: {flags.shape[0]} states, expected 2 x {n3}")
    return {a: controller_from_flags(flags[i * n3:(i + 1) * n3])[0] for i, a in enumerate(REACH_ARMS)}, seconds


# ---------------------------------------------------------------- reach controllers (the target in the specification)
_REACH_PROBLEMS, _REACH = {}, {}


REACH_ARMS = ("right", "left")      # robot id 0, 1 in the common specification (state x[3])


def local_box(pr, lo, hi):
    """A box of one arm (its base frame) in that arm's LOCAL grid frame, snapped so that it contains exactly the cell
    centres the per-arm test contains (float32 centres lb + k eta against the float32 box, as in reference_synthesis
    and in a per-arm pFaces run): from a quarter cell before its first cell to a quarter cell after its last, per
    axis. None if it contains no cell. Without the snap a face lying exactly on a row of cell centres could fall on
    the other side after the shift by lb (T9's pencil box, 2026-12-11: 1980 cells differed from the reference)."""
    lo32, hi32 = np.asarray(lo, np.float32), np.asarray(hi, np.float32)
    out_lo, out_hi = np.zeros(3), np.zeros(3)
    for i in range(3):
        c = (pr.lb[i] + np.arange(int(pr.steps[i]), dtype=np.float32) * pr.eta[i]).astype(np.float32)
        k = np.where((c >= lo32[i]) & (c <= hi32[i]))[0]
        if not len(k):
            return None
        out_lo[i], out_hi[i] = (k[0] - 0.25) * float(pr.eta[i]), (k[-1] + 0.25) * float(pr.eta[i])
    return out_lo, out_hi


def common_reach_spec(problems, targets, header_path, project, half_cells=0.5, safety=False):
    """ONE specification file for BOTH arms, as on the Frankas (dual_franka_common_*_id_online.cfg,
    --coordination-mode common-controller-spec; user 2026-12-01: "the specification file is combined, only the
    controllers are separate"): state x = [px, py, pz, robot_id], robot_id constant (0 = right arm / knife, 1 = left
    arm / gripper). It holds BOTH arms' targets and each arm's own keep-outs, every box conditioned on its arm's id;
    pFaces synthesizes it once and each arm's controller is its id slice of the result.
    Positions are in each arm's LOCAL grid frame (its base frame minus its grid's lower corner), so both arms share
    one grid. targets: {arm: target cell index (3,) or None}.
    safety=True: the SAFETY specification of both arms in the same form (user 2026-12-01: "combine the safety
    specification too like the frankas"): no targets; the safe set is the whole grid for both ids, the keep-outs are
    the same id-conditioned boxes, and the positions grow by the disturbance bound w_max (the id does not)."""
    f = lambda v: ",".join(f"{float(x):.6f}" for x in v)                         # noqa: E731
    pr0 = problems[REACH_ARMS[0]]
    if any(not np.array_equal(problems[a].steps, pr0.steps) for a in REACH_ARMS):
        raise RuntimeError("common reach spec: the two arms' grids differ in size")
    dt, L, eta = pr0.delta, pr0.lit, pr0.eta.astype(float)
    ub = (pr0.steps - 1) * eta + eta * 1e-3
    # the robot-id interval of a box: a TARGET must contain its whole id cell (id +- 0.5, as the position intervals
    # contain their whole cell); a keep-out only has to meet its own id cell and must not touch the other arm's
    box = lambda lo, hi, i, w: ",".join(f"{{{a:.4f},{b:.4f}}}" for a, b in zip(lo, hi)) + f",{{{i - w:.2f},{i + w:.2f}}}"   # noqa: E731
    # (the safe set of the safety specification: the whole grid, both ids: id centre 0.5, half width 1)
    obstacles, tgts = [], []
    for i, a in enumerate(REACH_ARMS):
        pr = problems[a]
        lb = pr.lb.astype(float)
        for b in pr.world.avoid:
            lb_ = local_box(pr, b.lo, b.hi)
            if lb_ is not None:                                  # (a box outside the grid marks no cell)
                obstacles.append(f'type="rectangle"; h="{box(lb_[0], lb_[1], i, 0.25)}";}}   # {a} arm: {b.name}')
        if targets.get(a) is not None:
            c, hw = np.asarray(targets[a], float) * eta, float(half_cells) * eta
            tgts.append(f'type="rectangle"; h="{box(c - hw, c + hw, i, 0.5)}";}}   # {a} arm (robot id {i})')
    obs = "\n".join(f"\tob{j + 1}{{{t}" for j, t in enumerate(obstacles))
    tg = "\n".join(f"\tt{j + 1}{{{t}" for j, t in enumerate(tgts))
    w = pr0.w_max
    growth = (f'rr1 = "r[0] + {dt * w:.6f}{L}"; rr2 = "r[1] + {dt * w:.6f}{L}"; rr3 = "r[2] + {dt * w:.6f}{L}"; rr4 = "0.0";'
              if safety else 'rr1 = "0.0"; rr2 = "0.0"; rr3 = "0.0"; rr4 = "0.0";')
    spec = (f'safe{{ count="1"; s1{{type="rectangle"; h="{box(np.zeros(3), ub, 0.5, 1.0)}";}} }}' if safety
            else f'target{{ count="{len(tgts)}";\n{tg}\n}}')
    return f"""# generated by nova2scots.synthesis: COMMON {'safety' if safety else 'reach'} specification of both arms (as on the Frankas)
# x = [px, py, pz, robot_id] in each arm's local grid frame (mm); robot_id 0 = {REACH_ARMS[0]} arm, 1 = {REACH_ARMS[1]} arm
project_name = "{project}";
synthesis_pack = "off";
extra_include_file = "{header_path}";
after_oars_callback = "true";
data = "raw";
save_transitions = "false";
save_controller = "true";
implement = "no";
samplingperiod = "{dt:.6f}";
states{{ dim = "4"; eta = "{f(eta)},1.000000"; lb = "0.000000,0.000000,0.000000,0.000000"; ub = "{f(ub)},1.001000"; err = "0,0,0,0"; }}
inputs{{ dim = "3"; eta = "{f(pr0.ueta)}"; lb = "{f(pr0.ulb)}"; ub = "{f(pr0.uub)}"; err = "0,0,0"; }}
post{{ useode = "false"; xx1 = "x[0] + {dt:.6f}{L}*u[0]"; xx2 = "x[1] + {dt:.6f}{L}*u[1]"; xx3 = "x[2] + {dt:.6f}{L}*u[2]"; xx4 = "x[3]"; }}
growth{{ useode = "false"; maxposts = "64"; {growth} }}
{spec}
obstacles{{ count="{len(obstacles)}";
{obs}
}}
"""


def common_zones_header(problems, speed_3d=None):
    """The speed zones of both arms as input restrictions, each arm's under its robot id (x[3])."""
    L = problems[REACH_ARMS[0]].lit
    lines = ["// generated by nova2scots.synthesis: speed zones of both arms (robot id = x[3]) as input restrictions",
             "void post_ODE(concrete_t* xx, concrete_t* rr, const concrete_t* x, const concrete_t* r, const concrete_t* u) {",
             "  concrete_t s = fmax(fabs(u[0]), fmax(fabs(u[1]), fabs(u[2])));",
             f"  concrete_t cap = 0.0{L};"]
    for i, a in enumerate(REACH_ARMS):
        pr = problems[a]
        lb = pr.lb.astype(np.float32)
        lines.append(f"  if (x[3] {'<' if i == 0 else '>='} 0.5{L}) {{   // {a} arm")
        lines.append(f"    cap = {pr.world.free_cap:.6f}{L};")
        for zone in reversed(pr.world.zones):
            lb_ = local_box(pr, zone.box.lo, zone.box.hi)
            if lb_ is None:
                continue
            lo, hi = lb_[0].astype(np.float32), lb_[1].astype(np.float32)
            cond = " && ".join(f"x[{j}] >= {lo[j]:.6f}{L} && x[{j}] <= {hi[j]:.6f}{L}" for j in range(3))
            lines.append(f"    if ({cond}) cap = {zone.cap:.6f}{L};   // {zone.box.name}")
        lines.append("  }")
    lines += [f"  if (s > cap + 0.5{L}) {{ xx[0] = 1.0e9{L}; }}   // not admissible here"]
    if speed_3d is not None:
        lines += [f"  if (u[0]*u[0] + u[1]*u[1] + u[2]*u[2] > {float(speed_3d) ** 2 + 1.0:.6f}{L}) {{ xx[0] = 1.0e9{L}; }}"
                  "   // faster than the tip-speed cap"]
    return "\n".join(lines + ["}", ""])


def reach_controller(cfg, arm, target_base, half_cells=0.5, keep=24, speed_3d=None, peer_target_base=None):
    """pFaces gb_fp in REACH mode (user 2026-11-30: "all commands from the SCOTS specification file, as on the
    Frankas"; 2026-12-01: "exactly like the Frankas: the specification file is combined, only the controllers are
    separate"). ONE specification (common_reach_spec) holds BOTH arms' targets (this arm's target_base and the other
    arm's peer_target_base, each in its own base frame), each arm's inflated keep-outs and its speed zones, all
    conditioned on the robot id; one pFaces run, and each arm's controller is its id slice. Growth 0, as in the Franka
    spec (nominal reach: with the disturbance bound the post of a 0.1 s step always contains its own cell and nothing
    is winning); every move the planner takes from it must ALSO be in the arm's robust safety controller.
    Returns (packed bits (n_x, ceil(n_u / 8)): (x, u) is a reach move of `arm`, cell index of its target)."""
    from .controller import config_hash
    h = config_hash(cfg)
    for a in REACH_ARMS:
        if (a, h) not in _REACH_PROBLEMS:
            _REACH_PROBLEMS[(a, h)] = Problem(cfg, a)
    prs = {a: _REACH_PROBLEMS[(a, h)] for a in REACH_ARMS}

    def cell(a, t):
        if t is None:
            return None
        k = np.floor((np.asarray(t, float) - prs[a].lb) / prs[a].eta + 0.5).astype(int)
        return None if (np.any(k < 0) or np.any(k >= prs[a].steps)) else k
    peer = next(a for a in REACH_ARMS if a != arm)
    k = cell(arm, target_base)
    if k is None:
        return None, None
    sp = None if speed_3d is None else float(speed_3d)
    key = lambda a, c: (a, h, tuple(int(v) for v in c), float(half_cells), sp)    # noqa: E731
    if key(arm, k) in _REACH:
        _REACH[key(arm, k)] = _REACH.pop(key(arm, k))             # (most recently used last)
        return _REACH[key(arm, k)], k
    targets = {arm: k, peer: cell(peer, peer_target_base)}
    out = OUT_DIR / f"reach_common_{os.getpid()}"
    out.mkdir(parents=True, exist_ok=True)
    header = out / "zones.h"
    header.write_text(common_zones_header(prs, sp))
    project = "reach_common"
    (out / f"{project}.cfg").write_text(common_reach_spec(prs, targets, header, project, half_cells))
    raw = out / f"{project}.raw"
    raw.unlink(missing_ok=True)
    result = subprocess.run([str(PFACES), "-G", "-d", "1", "-k", f"{VARIANT}@{KERNEL}", "-cfg", f"{project}.cfg", "-p"],
                            cwd=out, capture_output=True, text=True, timeout=600)
    if result.returncode != 0 or not raw.exists():
        tail = "\n".join((result.stdout + result.stderr).splitlines()[-12:])
        raise RuntimeError(f"pFaces reach synthesis failed (common specification of both arms):\n{tail}")
    _, flags = read_raw(raw)
    raw.unlink()
    n3 = prs[arm].n_x
    if flags.shape[0] != 2 * n3:
        raise RuntimeError(f"common reach spec: {flags.shape[0]} states, expected 2 x {n3}")
    for i, a in enumerate(REACH_ARMS):                             # each arm's controller = its robot-id slice
        if targets[a] is not None:                                 # reach mode: bit 0 = (x, u) first brings x into the winning set
            _REACH[key(a, targets[a])] = np.packbits((flags[i * n3:(i + 1) * n3] & 0x01).astype(bool), axis=1)
    _REACH[key(arm, k)] = _REACH.pop(key(arm, k))
    while len(_REACH) > keep:
        _REACH.pop(next(iter(_REACH)))
    return _REACH[key(arm, k)], k


def reach_inputs(bits, ctrl, p_base):
    """Boolean (n_u,) of the reach controller's moves at the cell of p_base (None outside the grid)."""
    c = ctrl.cell(p_base)
    if c is None:
        return None
    return np.unpackbits(bits[c], count=ctrl.inputs.shape[0]).astype(bool)

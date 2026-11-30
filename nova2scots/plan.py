"""
Prioritized space-time planning of a two-arm task with SCOTS-style reach-avoid controllers (task a: side swap).

  1. Leader (tasks.swap.plan.leader, right / knife): holds leader_delay s, then 3D reach-avoid start -> goal.
         state  tip p (leader base frame), grid eta_x;  input u in {-u_max, 0, u_max}^3 held for delta
         post   p + delta u, growth r + delta w_max (the model of the safety controllers)
         avoid  the same inflated keep-outs, reach limits and speed zones as the safety controllers
  2. Follower (left / gripper): 4D space-time reach-avoid, state (p, t), t+ = t + delta exactly. The leader's
         planned path becomes boxes in (x, y, z, t): per group of time slices, the bounding box of the leader tip
         (+- one step), inflated by the separation budget (separation_inflation).
  3. Each controller is rolled out on the abstraction (among the synthesized inputs, the one heading most
         directly to the goal); both paths share one clock.

Backends: pFaces (gb_fp.cmem, reach mode: flags 0x01 = controller) when installed, else numpy (same
abstraction: a cell joins the winning set at iteration k when some admissible input keeps its whole post box
inside the set of iteration k - 1; its controller is those inputs).

Adapted from rob8501_safe_teleop/coop_plan/{planner,validate,execute}.py (this group, 2026-11): the task and
plan parameters live in config/params.yaml (tasks.swap), tip errors per arm, the numpy backend is new, the
checks include the shaft-camera distance.
"""

import hashlib
import itertools
import json
import subprocess
import time

import numpy as np

from . import monitors as mon
from .arm import Arm
from .config import tip_error
from .controller import config_hash
from .geometry import arm_offset, build_arm_world
from .synthesis import CACHE, KERNEL, PFACES, pfaces_available, read_raw
from .vendor import kinematics as kin

OUT = CACHE / "plan"
STREAM_HZ = 50.0
ARMS = ("right", "left")


PLAN_VERSION = 16          # 2: final approach from the goal-box edge to the goal centre; 3: cut tasks go down / up together; 5: T2 gripper glides (dips); 6: side cuts (hold / peel / saw); 15: every task collaborative (coop.py)


def plan_hash(cfg, task="swap"):
    """Everything a plan depends on: the safety config (controllers) and the task section."""
    task_cfg = {k: v for k, v in dict(cfg.tasks[task]).items() if k != "execute"}     # execution settings: runtime only
    if cfg.tasks[task].get("mode") == "sequence":                                     # its legs' task sections too
        task_cfg["_legs"] = {l["task"]: {k: v for k, v in dict(cfg.tasks[l["task"]]).items() if k != "execute"}
                             for l in cfg.tasks[task].legs}
    used = {k: cfg.monitors[k] for k in ("tip_separation_R", "tool_separation_R", "shaft_min_distance")}   # the plan checks use these
    used["coop_defaults"] = dict(cfg.get("coop_defaults") or {})                       # the collaborative planner
    from pathlib import Path                                                           # ... and its code
    used["coop_code"] = hashlib.sha1(b"".join((Path(__file__).parent / f).read_bytes()
                                              for f in ("coop.py", "routes.py"))).hexdigest()[:12]
    blob = json.dumps([task_cfg, used], sort_keys=True, default=str)
    return hashlib.sha1((config_hash(cfg) + blob + f"v{PLAN_VERSION}").encode()).hexdigest()[:16]


def separation_inflation(cfg, task):
    """Centre-to-centre distance the follower's cell centre keeps from the leader's planned tip (mm): tip-tip
    threshold (R_sep + both tip errors + prediction margin) + one follower step + half a cell diagonal."""
    pl = task.plan
    pred = 2.0 * cfg.model.w_max * cfg.timing.tau
    return (cfg.monitors.tip_separation_R + tip_error(cfg, "right") + tip_error(cfg, "left") + pred
            + pl.u_max * pl.delta + pl.eta_x / 2 * np.sqrt(3))


class ReachProblem:
    """One arm's reach-avoid problem in its base frame; dims 3 (p) or 4 (p, t)."""

    def __init__(self, cfg, task, arm, start_world, goal_world, extra_avoid=(), with_time=False):
        self.cfg, self.task, self.arm, self.with_time = cfg, task, arm, with_time
        pl = task.plan
        self.delta, self.u_max = pl.delta, pl.u_max
        self.world = build_arm_world(cfg, arm)
        self.offset = arm_offset(cfg, arm)
        bx, by, bz = pl.band_xy["x"], pl.band_xy["y"], pl.band_z
        lo = np.array([bx[0], by[0], bz[0]]) + self.offset
        hi = np.array([bx[1], by[1], bz[1]]) + self.offset
        eta = pl.eta_x
        self.lb = list(lo) + ([0.0] if with_time else [])
        self.eta = [eta] * 3 + ([self.delta] if with_time else [])
        steps = [int(np.floor((h - l) / eta + 1e-6)) + 1 for l, h in zip(lo, hi)]
        if with_time:
            steps.append(int(np.floor(pl.horizon / self.delta + 1e-6)) + 1)
        self.steps = np.array(steps)
        # a hair (eta/1000) past the last cell centre, so pFaces (float32, printed bounds) counts the same grid with
        # non-round (registered) arm offsets; see synthesis.Problem
        self.ub = [l + (s - 1) * e + e * 1e-3 for l, s, e in zip(self.lb, self.steps, self.eta)]
        self.start = np.asarray(start_world, float) + self.offset
        self.goal = np.asarray(goal_world, float) + self.offset
        tol = task.goal_tolerance
        # target clipped to the grid: a target reaching past the domain edge stalls gb_fp's reach iteration
        self.target = [(max(g - tol, l), min(g + tol, h)) for g, l, h in zip(self.goal, self.lb, self.ub)] \
            + ([(0.0, self.ub[3])] if with_time else [])
        t_all = [(-1.0, pl.horizon + 1.0)] if with_time else []
        self.avoid = [([(l, h) for l, h in zip(b.lo, b.hi)] + t_all, b.name) for b in self.world.avoid]
        self.avoid += list(extra_avoid)
        self.u_values = np.array([[a, b, c] for c in (-1, 0, 1) for b in (-1, 0, 1) for a in (-1, 0, 1)],
                                 float) * self.u_max            # pFaces order: dimension 0 fastest
        self.n_x = int(np.prod(self.steps))

    # -------------------------------------------------------------- pFaces
    def zones_header(self):
        lines = ["// generated by nova2scots/plan.py: speed zones of the safety controllers",
                 "void post_ODE(concrete_t* xx, concrete_t* rr, const concrete_t* x, const concrete_t* r, const concrete_t* u) {",
                 "  concrete_t s = fmax(fabs(u[0]), fmax(fabs(u[1]), fabs(u[2])));",
                 f"  concrete_t cap = {self.world.free_cap:.6f}f;"]
        for zone in reversed(self.world.zones):
            lo, hi = zone.box.lo, zone.box.hi
            cond = " && ".join(f"x[{i}] >= {lo[i]:.6f}f && x[{i}] <= {hi[i]:.6f}f" for i in range(3))
            lines.append(f"  if ({cond}) cap = {zone.cap:.6f}f;")
        lines += ["  if (s > cap + 0.5f) { xx[0] = 1.0e9f; }", "}", ""]
        return "\n".join(lines)

    def cfg_text(self, header, project):
        f = lambda v: ",".join(f"{x:.6f}" for x in v)                         # noqa: E731
        dt, w = self.delta, self.cfg.model.w_max
        n = 4 if self.with_time else 3
        post = "; ".join(f'xx{i + 1} = "x[{i}] + {dt:.6f}f*u[{i}]"' for i in range(3))
        growth = "; ".join(f'rr{i + 1} = "r[{i}] + {dt * w:.6f}f"' for i in range(3))
        if self.with_time:
            post += f'; xx4 = "x[3] + {dt:.6f}f"'
            growth += '; rr4 = "0.0f"'                                         # time advances exactly
        box = lambda b: ",".join(f"{{{lo:.4f},{hi:.4f}}}" for lo, hi in b)     # noqa: E731
        obstacles = "\n".join(f'\tob{i + 1}{{type="rectangle"; h="{box(b)}";}}   # {name}'
                              for i, (b, name) in enumerate(self.avoid))
        u = self.u_max
        return f'''# generated by nova2scots/plan.py: {self.arm} arm reach-avoid ({n}D)
project_name = "{project}";
synthesis_pack = "off";
extra_include_file = "{header}";
after_oars_callback = "true";
data = "raw";
save_transitions = "false";
save_controller = "true";
implement = "no";
samplingperiod = "{dt:.6f}";
states{{ dim = "{n}"; eta = "{f(self.eta)}"; lb = "{f(self.lb)}"; ub = "{f(self.ub)}"; err = "{",".join(["0"] * n)}"; }}
inputs{{ dim = "3"; eta = "{u:.6f},{u:.6f},{u:.6f}"; lb = "{-u:.6f},{-u:.6f},{-u:.6f}"; ub = "{u:.6f},{u:.6f},{u:.6f}"; err = "0,0,0"; }}
post{{ useode = "false"; {post}; }}
growth{{ useode = "false"; maxposts = "64"; {growth}; }}
target{{ count="1"; t1{{type="rectangle"; h="{box(self.target)}";}} }}
obstacles{{ count="{len(self.avoid)}";
{obstacles}
}}
'''

    def synthesize_pfaces(self, name):
        if len(self.avoid) > 50:
            raise ValueError(f"{len(self.avoid)} avoid boxes > pFaces limit 50: raise plan.slices_per_box")
        out = OUT / name
        out.mkdir(parents=True, exist_ok=True)
        header = out / "zones.h"
        header.write_text(self.zones_header())
        cfg_path = out / f"{name}.cfg"
        cfg_path.write_text(self.cfg_text(header, name))
        raw = out / f"{name}.raw"
        raw.unlink(missing_ok=True)
        result = subprocess.run([str(PFACES), "-G", "-d", "1", "-k", f"gb_fp.cmem@{KERNEL}", "-cfg", cfg_path.name, "-p"],
                                cwd=out, capture_output=True, text=True, timeout=1800)
        (out / "pfaces.log").write_text(result.stdout + result.stderr)
        if result.returncode != 0 or not raw.exists():
            raise RuntimeError(f"pFaces failed ({out / 'pfaces.log'}):\n" + "\n".join(result.stdout.splitlines()[-12:]))
        meta, flags = read_raw(raw)
        if (int(meta["x-width"]), int(meta["u-width"])) != (self.n_x, 27):
            raise RuntimeError(f"unexpected grid {meta['x-width']} x {meta['u-width']}")
        raw.unlink()                                                    # large; the plan is saved instead
        return (flags & 0x01).astype(bool) & ~(flags & 0x04).astype(bool)

    # -------------------------------------------------------------- numpy
    def synthesize_numpy(self, max_iter=2000):
        """Reach-avoid fixed point on the same abstraction (float32 like pFaces)."""
        F = np.float32
        n = len(self.steps)
        k = np.stack(np.unravel_index(np.arange(self.n_x), self.steps, order="F"), axis=1)
        lb, eta = np.array(self.lb, F), np.array(self.eta, F)
        x = (lb + k.astype(F) * eta).astype(F)
        ub = np.array(self.ub, F)
        half = eta / F(2.0)
        rr = np.full(n, F(self.eta[0] / 2.0 + self.delta * self.cfg.model.w_max), F)
        if self.with_time:
            rr[3] = F(0.0)
        inside = lambda pts, box: np.all([(pts[:, i] >= F(lo)) & (pts[:, i] <= F(hi))       # noqa: E731
                                          for i, (lo, hi) in enumerate(box)], axis=0)
        avoid = np.zeros(self.n_x, bool)
        for box, _ in self.avoid:
            avoid |= inside(x, box)
        target = inside(x, self.target) & ~avoid
        cap = np.full(self.n_x, F(self.world.free_cap), F)
        for zone in reversed(self.world.zones):
            cap = np.where(inside(x[:, :3], list(zip(zone.box.lo, zone.box.hi))), F(zone.cap), cap)
        n_u = len(self.u_values)
        sym_lo = np.empty((n_u, self.n_x, n), np.int64)
        sym_hi = np.empty_like(sym_lo)
        admissible = np.empty((n_u, self.n_x), bool)
        for j, u in enumerate(self.u_values.astype(F)):
            step = np.r_[F(self.delta) * u, [F(self.delta)] if self.with_time else []].astype(F)
            xx = (x + step).astype(F)
            plo, phi = (xx - rr).astype(F), (xx + rr).astype(F)
            ok = np.all((plo >= lb) & (phi <= ub), axis=1)
            admissible[j] = ok & ~(np.max(np.abs(u)) > cap + F(0.5)) & ~avoid
            sym_lo[j] = np.floor(((plo - lb) + half) / eta).astype(np.int64)
            sym_hi[j] = np.floor(((phi - lb) + half) / eta).astype(np.int64)
        sym_lo, sym_hi = np.clip(sym_lo, 0, self.steps - 1), np.clip(sym_hi, 0, self.steps - 1) + 1
        corners = list(itertools.product((0, 1), repeat=n))
        W = target.copy()
        allowed = np.zeros((self.n_x, n_u), bool)
        for _ in range(max_iter):
            S = np.zeros(tuple(self.steps + 1), np.int32)
            g = W.reshape(self.steps, order="F").astype(np.int32)
            for axis in range(n):
                g = g.cumsum(axis)
            S[tuple(slice(1, None) for _ in range(n))] = g
            new = np.zeros(self.n_x, bool)
            for j in range(n_u):
                a, b = sym_lo[j], sym_hi[j]
                count = np.zeros(self.n_x, np.int64)
                for c in corners:
                    idx = tuple(np.where(c[i], b[:, i], a[:, i]) for i in range(n))
                    count += (-1) ** (n - sum(c)) * S[idx]
                good = admissible[j] & (count == np.prod(b - a, axis=1)) & ~W
                allowed[good, j] = True
                new |= good
            if not new.any():
                break
            W |= new
        return allowed

    def synthesize(self, name, backend):
        start = time.monotonic()
        self.allowed = self.synthesize_pfaces(name) if backend == "pfaces" else self.synthesize_numpy()
        self.domain = self.allowed.any(axis=1)
        return time.monotonic() - start

    # -------------------------------------------------------------- rollout
    def cell(self, x):
        k = np.floor((np.asarray(x, float) - self.lb) / self.eta + 0.5).astype(int)
        if np.any(k < 0) or np.any(k >= self.steps):
            return None
        flat, mul = 0, 1
        for i in range(len(k)):
            flat += k[i] * mul
            mul *= self.steps[i]
        return int(flat)

    def center(self, flat):
        k = np.array(np.unravel_index(flat, self.steps, order="F"))
        return np.array(self.lb) + k * np.array(self.eta)

    def in_target(self, x):
        return all(lo <= v <= hi for v, (lo, hi) in zip(x, self.target))

    def rollout(self, max_steps=400):
        """Nominal path (world frame): cell centres visited, inputs, times. None if the start is not winning."""
        x = np.r_[self.start, 0.0] if self.with_time else self.start.copy()
        c = self.cell(x)
        if c is None or not (self.domain[c] or self.in_target(self.center(c))):
            return None
        xs, us, prev = [self.center(c)], [], None
        for _ in range(max_steps):
            x = xs[-1]
            if self.in_target(x):
                break
            cand = self.u_values[self.allowed[self.cell(x)]]
            cost = np.linalg.norm(x[:3] + self.delta * cand - self.goal, axis=1)
            if prev is not None:
                cost = cost + 1e-3 * np.linalg.norm(cand - prev, axis=1)        # prefer smooth on ties
            u = cand[int(np.argmin(cost))]
            x_next = np.r_[x[:3] + self.delta * u, x[3] + self.delta] if self.with_time else x + self.delta * u
            c = self.cell(x_next)
            if c is None:
                raise RuntimeError(f"rollout left the grid at {x_next}")
            xs.append(self.center(c))
            us.append(u)
            prev = u
        else:
            raise RuntimeError("rollout did not reach the target")
        xs = np.array(xs)
        t = xs[:, 3] if self.with_time else np.arange(len(xs)) * self.delta
        return {"p": xs[:, :3] - self.offset, "u": np.array(us), "t": t}


def occupancy_boxes(cfg, task, leader_path, follower_offset):
    """Leader path -> avoid boxes in the follower's (x, y, z, t), follower base frame."""
    pl = task.plan
    dt, k_box = pl.delta, pl.slices_per_box
    infl = separation_inflation(cfg, task)
    t, p = leader_path["t"], leader_path["p"]
    t_end = pl.horizon + 1.0
    boxes = []
    for t0 in np.arange(0.0, pl.horizon + 1e-9, dt * k_box):
        t1 = t0 + dt * k_box
        ts = np.linspace(t0 - dt, t1 + dt, 12)
        pts = np.array([[np.interp(s, t, p[:, i]) for i in range(3)] for s in ts])   # holds the end pose after t[-1]
        lo, hi = pts.min(0) - infl + follower_offset, pts.max(0) + infl + follower_offset
        boxes.append(([(a, b) for a, b in zip(lo, hi)] + [(t0 - dt / 2, t1 + dt / 2)], f"leader {t0:.2f}-{t1:.2f} s"))
        if t0 > t[-1] + dt:                                           # leader parked: one box to the end
            boxes[-1] = (boxes[-1][0][:3] + [(t0 - dt / 2, t_end)], f"leader parked from {t0:.2f} s")
            break
    return boxes, infl


def orbit_paths(task, dt=0.1):
    """Both tips rotate about their common midpoint AT THE SAME TIME (tasks.<task>.orbit): the separation vector
    d = left - right turns from its start to its goal direction (clockwise or not), its length goes from |d_start| to
    |d_goal|; mid-way its y part is squashed by y_scale and the midpoint dips toward the front by front_dip (the arms'
    certified region ends at y ~ 342). Cosine timing (smooth start and stop). Each 0.1 s step moves a whole number of
    mm per axis, i.e. an input on the safety controllers' grid (10 mm/s steps, |u| <= 30), so plan.check certifies
    every step like any reach-avoid plan; the geometry (tips, shafts, keep-outs, IK) is checked there too."""
    o = task.orbit
    s = {a: np.asarray(task[f"start_{a}"], float) for a in ARMS}
    g = {a: np.asarray(task[f"goal_{a}"], float) for a in ARMS}
    m0, m1 = (s["right"] + s["left"]) / 2, (g["right"] + g["left"]) / 2
    d0, d1 = s["left"] - s["right"], g["left"] - g["right"]
    a0, a1 = np.arctan2(d0[1], d0[0]), np.arctan2(d1[1], d1[0])
    da = (a1 - a0) % (2 * np.pi)
    if o.clockwise:
        da -= 2 * np.pi
    r0, r1 = np.hypot(*d0[:2]), np.hypot(*d1[:2])
    n = int(np.ceil(abs(da) * max(r0, r1) / 2 / (o.speed * dt)))
    f = (1 - np.cos(np.linspace(0, np.pi, n + 1))) / 2
    bump = np.sin(np.pi * f)
    phi, r = a0 + da * f, r0 + (r1 - r0) * f
    d = np.column_stack([r * np.cos(phi), r * np.sin(phi) * (1 - (1 - o.y_scale) * bump), d0[2] + (d1[2] - d0[2]) * f])
    m = m0 + (m1 - m0) * f[:, None]
    m[:, 1] -= o.front_dip * bump
    paths = {}
    for arm, sign in (("right", -1.0), ("left", 1.0)):
        p = np.round(m + sign * d / 2)
        p[0], p[-1] = np.round(s[arm]), np.round(g[arm])
        u = np.diff(p, axis=0) / dt
        if np.abs(u).max() > 30.0 + 1e-9:
            raise RuntimeError(f"orbit: {arm} needs {np.abs(u).max():.0f} mm/s per axis (> 30): lower orbit.speed")
        paths[arm] = {"p": p, "u": u, "t": np.arange(n + 1) * dt}
    return paths


def cross_paths(task, dt=0.1):
    """Both tips move AT THE SAME TIME on straight lines (top view) from start to goal that cross each other
    (tasks.<task>.cross): one tip arcs up (lift_right) while the other dips (lift_left) by a half sine, so at the
    crossing they pass one over the other; cosine timing; lag_steps (x 0.1 s) delays the left (> 0) or the right
    (< 0). Each 0.1 s step moves a whole number of mm per axis (safety-controller input grid); plan.check certifies
    every step and checks tips, shafts, keep-outs and IK."""
    c = task.cross
    s = {a: np.asarray(task[f"start_{a}"], float) for a in ARMS}
    g = {a: np.asarray(task[f"goal_{a}"], float) for a in ARMS}
    length = max(np.linalg.norm((g[a] - s[a])[:2]) for a in ARMS)
    n = int(np.ceil(length / (c.speed * dt)))
    lag = int(c.get("lag_steps", 0))
    total = n + abs(lag)
    k = np.arange(total + 1)
    paths = {}
    for arm, lift, delay in (("right", c.lift_right, max(-lag, 0)), ("left", c.lift_left, max(lag, 0))):
        f = (1 - np.cos(np.pi * np.clip((k - delay) / n, 0.0, 1.0))) / 2
        p = s[arm] + (g[arm] - s[arm]) * f[:, None]
        p[:, 2] += lift * np.sin(np.pi * f)
        p = np.round(p)
        p[0], p[-1] = np.round(s[arm]), np.round(g[arm])
        u = np.diff(p, axis=0) / dt
        if np.abs(u).max() > 30.0 + 1e-9:
            raise RuntimeError(f"cross: {arm} needs {np.abs(u).max():.0f} mm/s per axis (> 30): lower cross.speed")
        paths[arm] = {"p": p, "u": u, "t": k * dt}
    return paths


def sequence_paths(cfg, task, log=print, dt=0.1):
    """tasks.<task>.legs: other (geometric) tasks run one after the other, each forward (start -> goal) or back (the
    same path reversed), joined by pause_s holds; each leg must start where the previous one ended. plan.check then
    checks the whole sequence like any plan. Jaw openings (side-cut legs) are carried along; 0 elsewhere."""
    nodes = {a: [] for a in ARMS}
    jaws = {a: [] for a in ARMS}
    any_jaw = {a: False for a in ARMS}
    legs_coop = []
    for leg in task.legs:
        back = leg.get("direction", "forward") == "back"
        if back and cfg.tasks[leg["task"]].get("mode") == "coop":   # collaborative: planned from the goals (not replayed)
            from .coop import coop_paths
            sub, rep = coop_paths(cfg, cfg.tasks[leg["task"]], log=lambda *x: None, reverse=True)
            back = False
        else:
            sub, rep = plan_task(cfg, leg["task"], "auto", log=lambda *x: None)
            rep = rep.get("coop")
        if rep:
            legs_coop.append({"leg": f"{leg['task']} ({leg.get('direction', 'forward')})",
                              **{k: rep[k] for k in ("duration_s", "both_moving_s", "leader_s", "leaders_elected", "events")}})
        for a in ARMS:
            p = np.asarray(sub[a]["p"], float)
            j = np.asarray(sub[a]["jaw"], float) if "jaw" in sub[a] else np.zeros(len(p))
            any_jaw[a] |= "jaw" in sub[a]
            if back:
                p, j = p[::-1], j[::-1]
            if nodes[a]:
                last = nodes[a][-1][-1]
                if not np.allclose(last, p[0]):
                    raise RuntimeError(f"sequence: leg {leg['task']} starts at {p[0].tolist()} but {a} is at {last.tolist()}")
                n_pause = int(round(float(task.get('pause_s', 1.0)) / dt))
                nodes[a].append(np.repeat(last[None, :], n_pause, axis=0))
                jaws[a].append(np.repeat(jaws[a][-1][-1:], n_pause))
                p, j = p[1:], j[1:]
            nodes[a].append(p)
            jaws[a].append(j)
    out = {}
    for a in ARMS:
        p = np.vstack(nodes[a])
        out[a] = {"p": p, "u": np.diff(p, axis=0) / dt, "t": np.arange(len(p)) * dt}
        if any_jaw[a]:
            out[a]["jaw"] = np.concatenate(jaws[a])
    log("  sequence: " + " -> ".join(f"{l['task']} ({l.get('direction', 'forward')})" for l in task.legs))
    return out, legs_coop


def plan_task(cfg, task_name="swap", backend="auto", log=print):
    """Plan start -> goal for both arms (world mm). Returns (paths {arm: {p, u, t}}, report)."""
    task = cfg.tasks[task_name]
    pl = task.plan
    mode = task.get("mode", "reach_avoid")
    if mode == "orbit":
        log("  orbit: both tips rotate about their midpoint together (every step checked below)")
        return orbit_paths(task), {"backend": "orbit (geometric; certified by plan.check)"}
    if mode == "sequence":
        paths, legs_coop = sequence_paths(cfg, task, log)
        out = {"backend": "sequence (" + ", ".join(f"{l['task']} {l.get('direction', 'forward')}" for l in task.legs)
               + "; certified by plan.check)"}
        if legs_coop:                                     # collaboration per leg, and summed (pauses not counted)
            out["coop_legs"] = legs_coop
            out["coop"] = {"duration_s": round(sum(l["duration_s"] for l in legs_coop), 1),
                           "both_moving_s": round(sum(l["both_moving_s"] for l in legs_coop), 1),
                           "leader_s": {a: round(sum(l["leader_s"][a] for l in legs_coop), 1) for a in ARMS},
                           "leaders_elected": [x for l in legs_coop for x in l["leaders_elected"]],
                           "events": [dict(e, leg=l["leg"]) for l in legs_coop for e in l["events"]],
                           "route": "sequence"}
        return paths, out
    if mode == "cut":
        from .probe import cut_paths
        paths, rep = cut_paths(cfg, task)
        log(f"  cut: gripper holds at {rep['hold']} ({rep['hold_above_sponge_mm']:+g} mm), knife cuts "
            f"{rep['cut_length_mm']:.0f} mm at {rep['cut_depth_mm']:g} mm deep, {rep.get('strokes', 1)} stroke(s)")
        return paths, {"backend": "cut (geometric; certified by plan.check)", "cut": rep}
    if mode == "side_cut":
        from .probe import side_cut_paths
        paths, rep = side_cut_paths(cfg, task)
        log(f"  side cut: knife slices at z {rep['cut_z']:g} ({rep['below_top_mm']:g} mm below the top), passes "
            f"{[(p['x'], p['y_in'], p.get('strokes', 1)) for p in rep['passes']]}; gripper grips at {rep['grip']} "
            f"({rep['grip_when']})")
        return paths, {"backend": "side cut (geometric; certified by plan.check)", "side_cut": rep}
    if mode == "probe":
        from .probe import probe_paths
        paths, points = probe_paths(cfg, task)
        log("  probe (T2 dry): " + "; ".join(f"({q['point'][0]:g}, {q['point'][1]:g}) down to z {q['lowest_z']:g} "
                                             f"({q['above_sponge_mm']:+g} mm)" for q in points))
        return paths, {"backend": "probe (geometric; certified by plan.check)", "probe_points": points}
    if mode == "coop":
        from .coop import coop_paths
        paths, rep = coop_paths(cfg, task, log)
        log(f"  coop ({rep['route']}): both arms choose their steps jointly; right of way elected "
            f"{rep['leaders_elected'] or 'never (no conflict)'}; {rep['both_moving_s']} of {rep['duration_s']} s with both "
            f"arms moving")
        out = {"backend": "coop (joint action pairs, elected right of way; certified by plan.check)", "coop": rep}
        if "probe_points" in rep:
            out["probe_points"] = rep["probe_points"]
        return paths, out
    if mode == "cross":
        log("  cross: both tips move together on crossing lines, one over the other (every step checked below)")
        return cross_paths(task), {"backend": "cross (geometric; certified by plan.check)"}
    if backend == "auto":
        backend = "pfaces" if pfaces_available() else "numpy"
    lead = pl.leader
    follow = "left" if lead == "right" else "right"
    starts = {a: np.asarray(task[f"start_{a}"], float) for a in ARMS}
    goals = {a: np.asarray(task[f"goal_{a}"], float) for a in ARMS}
    report = {"backend": backend}
    n_hold = int(round(pl.leader_delay / pl.delta))
    L = ReachProblem(cfg, task, lead, starts[lead], goals[lead])
    log(f"  leader ({lead}): 3D reach-avoid, {L.n_x} cells x 27 inputs ({backend}) ...")
    report["leader_s"] = L.synthesize(f"{lead}_leader", backend)
    report["leader_domain"] = int(L.domain.sum())
    leg = L.rollout()
    if leg is None:
        raise RuntimeError(f"{lead}: start {starts[lead]} is not in its reach-avoid domain")
    lp = {"p": np.vstack([np.repeat(starts[lead][None], n_hold + 1, 0), leg["p"][1:]]),
          "u": np.vstack([np.zeros((n_hold, 3)), leg["u"]]),
          "t": np.r_[np.arange(n_hold + 1) * pl.delta, n_hold * pl.delta + leg["t"][1:]]}
    lp = with_approach(lp, goals[lead])                     # before the follower: its occupancy includes the approach
    boxes, infl = occupancy_boxes(cfg, task, lp, arm_offset(cfg, follow))
    F = ReachProblem(cfg, task, follow, starts[follow], goals[follow], extra_avoid=boxes, with_time=True)
    log(f"  follower ({follow}): 4D space-time reach-avoid, {F.n_x} cells x 27 inputs, {len(F.avoid)} avoid boxes ...")
    report["follower_s"] = F.synthesize(f"{follow}_follower", backend)
    report["follower_domain"] = int(F.domain.sum())
    report["separation_inflation"] = infl
    fp = F.rollout()
    if fp is None:
        raise RuntimeError(f"{follow}: start is not in its space-time reach-avoid domain (cannot avoid the leader)")
    fp = {k: (np.asarray(v)[:, :3] if k == "p" else np.asarray(v)) for k, v in fp.items()}
    fp = with_approach(fp, goals[follow])
    return {lead: lp, follow: fp}, report


def approach(p_end, goal, t_end, step_speed=10.0, dt=0.1):
    """Final approach from the reach plan's end (the first cell inside the goal box, i.e. near its edge) to the goal
    centre, with inputs on the safety controllers' grid (step_speed per axis, each axis stopping when it arrives),
    so plan.check certifies it like every other segment. Returns {p, u, t} to append (without the first node)."""
    p = np.asarray(p_end, float).copy()
    steps = np.round((np.asarray(goal, float) - p) / (step_speed * dt)).astype(int)    # whole 1 mm steps per axis
    nodes, us, ts, t = [], [], [], float(t_end)
    while np.any(steps != 0):
        u = np.sign(steps) * step_speed
        n = int(np.min(np.abs(steps[steps != 0])))                       # until the next axis arrives
        p = p + u * n * dt
        t = t + n * dt
        steps = steps - np.sign(steps) * n
        nodes.append(p.copy())
        us.append(u)
        ts.append(round(t, 6))
    if not nodes:
        return None
    return {"p": np.array(nodes), "u": np.array(us), "t": np.array(ts)}


def with_approach(path, goal):
    tail = approach(path["p"][-1], goal, path["t"][-1])
    if tail is None:
        return path
    return {"p": np.vstack([path["p"], tail["p"]]), "u": np.vstack([path["u"], tail["u"]]),
            "t": np.r_[path["t"], tail["t"]]}


# ------------------------------------------------------------------ checks before anything moves
def reference(paths, settle=0.0):
    """Time-synchronized tip references (world, mm) at 50 Hz; each arm holds its end pose after it finishes."""
    t_end = max(p["t"][-1] for p in paths.values()) + settle
    t = np.arange(0.0, t_end + 1e-9, 1.0 / STREAM_HZ)
    return t, {arm: np.column_stack([np.interp(t, p["t"], p["p"][:, i]) for i in range(3)]) for arm, p in paths.items()}


def check(cfg, paths, controllers):
    """tip separation, shafts (+ pole, camera), keep-out margins, joints, and every planned input certified by the
    arm's safety controller at every 0.1 s sub-step."""
    t, ref = reference(paths)
    out = {"duration_s": float(t[-1])}
    from . import tools                     # 2026-11-30: surface distance of the two instruments' real shapes
    sep = tools.gap_many(cfg, ref["right"] - ref["left"])
    sep_th = tools.threshold(cfg)
    out["min_tip_separation"], out["tip_separation_threshold"] = float(sep.min()), sep_th
    joints, shafts, ik_fail = {}, {}, 0
    for arm, p in ref.items():
        a, off = Arm(cfg, arm), arm_offset(cfg, arm)
        q, qs = a.ik(p[0] + off, a.q_start), []
        for x in p:
            qn = a.ik(x + off, q) if q is not None else None
            if qn is None:
                ik_fail += 1
                qn = q
            q = qn
            qs.append(q)
        joints[arm] = np.array(qs)
        shafts[arm] = [tuple(s - off for s in a.shaft(qq)) for qq in qs]
    out["ik_failures"] = ik_fail
    shaft = np.array([mon.shafts(shafts["right"][k], shafts["left"][k], cfg).value for k in range(len(t))])
    out["min_shaft_distance"], out["shaft_threshold"] = float(shaft.min()), cfg.monitors.shaft_min_distance
    lo = np.array([lim[0] for lim in kin.JOINT_LIMITS_DEG])
    hi = np.array([lim[1] for lim in kin.JOINT_LIMITS_DEG])
    out["joint_limit_margin_deg"] = float(min(min((q - lo).min(), (hi - q).min()) for q in joints.values()))
    out["peak_joint_speed_deg_s"] = float(max(np.abs(np.diff(q, axis=0)).max() * STREAM_HZ for q in joints.values()))
    margin, uncertified, steps = np.inf, 0, 0
    for arm, path in paths.items():
        world, off = build_arm_world(cfg, arm), arm_offset(cfg, arm)
        margin = min(margin, min(b.distance(ref[arm] + off).min() for b in world.keepouts))
        ctrl, dt = controllers[arm], cfg.timing.delta
        for k, u in enumerate(path["u"]):
            n = int(round((path["t"][k + 1] - path["t"][k]) / dt))
            x = path["p"][k] + off
            for j in range(n):
                steps += 1
                safe = ctrl.safe_inputs(x + j * dt * u)
                if not len(safe) or not np.any(np.all(np.isclose(safe, u), axis=1)):
                    uncertified += 1
    out["min_keepout_margin"], out["uncertified_substeps"], out["substeps"] = float(margin), uncertified, steps
    out["ok"] = bool(sep.min() >= sep_th and shaft.min() >= cfg.monitors.shaft_min_distance and margin > 0
                     and ik_fail == 0 and out["joint_limit_margin_deg"] > 5.0 and uncertified == 0)
    return out, t, ref, joints


class PlanOperator:
    """Plan follower for one arm (arm base frame, mm): u_N(t) = v_ref(t + lead) + K (p_ref(t + lead) - p),
    |u_N|_inf <= u_max; lead = tau aims ahead so the arm is on schedule when the command takes effect."""

    def __init__(self, t, ref_world, offset, gain, u_max, settle, lead=0.0, arrived=None):
        self.arrived = arrived            # mm: after the plan's end, hold once within this of the end point (no hunting)
        self.t, self.ref = np.asarray(t, float), np.asarray(ref_world, float) + offset
        self.lead = lead
        self.vel = np.gradient(self.ref, self.t, axis=0)
        self.gain, self.u_max, self.t_end = gain, u_max, self.t[-1] + settle
        self._now = 0.0

    @property
    def done(self):
        return self._now >= self.t_end

    def reference(self, now):
        return np.array([np.interp(now, self.t, self.ref[:, i]) for i in range(3)]), \
            np.array([np.interp(now, self.t, self.vel[:, i]) if now <= self.t[-1] else 0.0 for i in range(3)])

    def command(self, p, now, rate=1.0):
        """now: plan-clock time; rate: plan-clock speed (0 = schedule stopped: no feed-forward, hold the point)."""
        self._now = now
        p_ref, v_ref = self.reference(now + self.lead * rate)
        if (self.arrived is not None and now >= self.t[-1]
                and np.linalg.norm(self.ref[-1] - np.asarray(p, float)) <= self.arrived):
            return np.zeros(3)            # arrived: a 2-3 mm correction rounds to a full grid step and overshoots
        u = rate * v_ref + self.gain * (p_ref - np.asarray(p, float))
        n = np.max(np.abs(u))
        return u * (self.u_max / n) if n > self.u_max else u


def load_or_make_plan(cfg, controllers, task_name="swap", backend="auto", log=print):
    """The checked plan for the current config: from results/cache/plan/<task>.npz, or planned now.
    Raises RuntimeError when the plan fails its checks (nothing is streamed then)."""
    path = OUT / f"{task_name}.npz"
    h = plan_hash(cfg, task_name)
    if path.exists():
        d = np.load(path, allow_pickle=False)
        if str(d["plan_hash"]) == h:
            data = {k: d[k] for k in d.files}
            data["report"] = json.loads(str(d["report"]))
            data["source"] = "cache"
            return data
    path.unlink(missing_ok=True)                          # never leave an old plan behind a failure
    start = time.monotonic()
    paths, report = plan_task(cfg, task_name, backend, log)
    checks, t, ref, joints = check(cfg, paths, controllers)
    report = dict(report, checks=checks, seconds=round(time.monotonic() - start, 1), task=task_name)
    if not checks["ok"]:
        raise RuntimeError(f"the plan failed its checks: {checks}")
    data = {"t": t, "right": ref["right"], "left": ref["left"], "q_right": joints["right"], "q_left": joints["left"],
            "right_nodes": paths["right"]["p"], "left_nodes": paths["left"]["p"],
            "right_node_t": paths["right"]["t"], "left_node_t": paths["left"]["t"]}
    for a in ARMS:                                        # jaw opening per node (T8), when the task sets one
        if "jaw" in paths[a]:
            data[f"{a}_jaw"] = np.asarray(paths[a]["jaw"], float)
    OUT.mkdir(parents=True, exist_ok=True)
    np.savez(path, plan_hash=h, report=json.dumps(report, default=float), **data)
    data.update(report=json.loads(json.dumps(report, default=float)), source="planned")
    return data

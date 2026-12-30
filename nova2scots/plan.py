"""
Two-arm plans: planning entry point, the whole-plan check and the plan follower.

  plan_task          mode coop: the collaborative planner (nova2scots/coop.py), both arms choosing one joint pair of
                     SCOTS-certified moves per step; mode sequence: coop legs one after the other (forward, or
                     planned again from their goals)
  check              before anything moves: tool separation, shafts (+ pole, camera), keep-out margins, joints, and
                     every planned input certified by the arm's safety controller
  PlanOperator       the follower: velocity feed-forward plus proportional position feedback, aimed tau ahead
  load_or_make_plan  the checked plan from the cache, or planned now

History: adapted from rob8501_safe_teleop/coop_plan (this group, 2026-11). The earlier fixed-leader / follower
reach-avoid planner and the scripted cut, probe, orbit and cross paths were removed for the submission (2026-12-11):
no task used them any more (git history before tag v1.0-final keeps them).
"""

import hashlib
import json
import time

import numpy as np

from . import monitors as mon
from .arm import Arm
from .controller import config_hash
from .geometry import arm_offset, build_arm_world, build_world
from .synthesis import CACHE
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
    used = {k: cfg.monitors[k] for k in ("tip_separation_R", "tool_separation_R", "shaft_min_distance")}
    used["tool_tip_error"] = cfg.monitors.get("tool_tip_error")   # the plan checks use these
    used["coop_defaults"] = dict(cfg.get("coop_defaults") or {})                       # the collaborative planner
    used["joint_limits"] = dict(cfg.get("joint_limits") or {})                         # (user 2026-12-30)
    from pathlib import Path                                                           # ... and its code
    used["coop_code"] = hashlib.sha1(b"".join((Path(__file__).parent / f).read_bytes()
                                              for f in ("coop.py", "routes.py", "joint.py", "arm.py"))).hexdigest()[:12]
    blob = json.dumps([task_cfg, used], sort_keys=True, default=str)
    return hashlib.sha1((config_hash(cfg) + blob + f"v{PLAN_VERSION}").encode()).hexdigest()[:16]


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
    """Plan start -> goal for both arms (world mm). Returns (paths {arm: {p, u, t}}, report).
    Two modes: coop (the collaborative planner, nova2scots/coop.py) and sequence (coop legs one after the other)."""
    task = cfg.tasks[task_name]
    mode = task.get("mode")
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
    if mode == "coop":
        from .coop import coop_paths
        paths, rep = coop_paths(cfg, task, log)
        rel = rep.get("relative")
        row = "when stuck or a conflict is predicted" if rep.get("elect_on_conflict") else "only when stuck"
        how = (f"SCOTS (relative controller of both arms) certifies and chooses each pair of moves; right of way {row}"
               if rel else "both arms choose their steps jointly")
        log(f"  coop ({rep['route']}): {how}; right of way elected "
            f"{rep['leaders_elected'] or 'never'}; {rep['both_moving_s']} of {rep['duration_s']} s with both "
            f"arms moving")
        out = {"backend": (f"coop (pairs chosen by the relative SCOTS controller, right of way {row}; "
                           "certified by plan.check)") if rel else
               "coop (joint action pairs, elected right of way; certified by plan.check)", "coop": rep}
        if "probe_points" in rep:
            out["probe_points"] = rep["probe_points"]
        return paths, out
    raise ValueError(f"task {task_name!r}: unknown mode {mode!r} (coop or sequence)")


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
    sep = tools.gap_pairs(cfg, ref["right"], ref["left"])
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
    rcm_ok = True
    if (cfg.get("rcm") or {}).get("enabled"):           # the tool pivots: the shaft's sideways offset at the pivot along
        lim = float(cfg.rcm.lateral_max) - float(cfg.rcm.get("allowance", 0.0))      # the whole plan (joints, FK)
        lat = {a: float(max(np.linalg.norm(Arm(cfg, a).pivot.lateral(q)) for q in joints[a])) for a in joints}
        out["rcm_max_lateral_mm"], out["rcm_lateral_limit_mm"] = {a: round(v, 4) for a, v in lat.items()}, lim
        rcm_ok = max(lat.values()) <= lim
    shaft = np.array([mon.shafts(shafts["right"][k], shafts["left"][k], cfg).value for k in range(len(t))])
    out["min_shaft_distance"], out["shaft_threshold"] = float(shaft.min()), cfg.monitors.shaft_min_distance
    lo = np.array([lim[0] for lim in kin.JOINT_LIMITS_DEG])
    hi = np.array([lim[1] for lim in kin.JOINT_LIMITS_DEG])
    out["joint_limit_margin_deg"] = float(min(min((q - lo).min(), (hi - q).min()) for q in joints.values()))
    out["peak_joint_speed_deg_s"] = float(max(np.abs(np.diff(q, axis=0)).max() * STREAM_HZ for q in joints.values()))
    # (user 2026-12-30) joint_limits on every streamed command, and no pose near a singularity
    # acceleration over one SCOTS step (timing.delta: the joint speed averaged over each step, its change from step
    # to step), the limit's own definition; and per 20 ms command, reported only (an input switch lands in one command)
    k = max(1, int(round(float(cfg.timing.delta) * STREAM_HZ)))
    def step_acc(q):
        v = (q[k:] - q[:-k]) / (k / STREAM_HZ)                  # deg/s over every window of one step
        return float(np.abs(v[k:] - v[:-k]).max(initial=0.0) / (k / STREAM_HZ))
    out["peak_joint_acc_deg_s2"] = float(max(step_acc(q) for q in joints.values()))
    out["peak_joint_acc_per_command_deg_s2"] = float(max(np.abs(np.diff(q, 2, axis=0)).max(initial=0.0) * STREAM_HZ ** 2
                                                         for q in joints.values()))
    jl = cfg.get("joint_limits")
    joint_ok = not jl or (out["peak_joint_speed_deg_s"] <= float(jl.max_vel_deg_s) + 1e-6
                          and out["peak_joint_acc_deg_s2"] <= float(jl.max_acc_deg_s2) + 1e-6)
    if jl:
        out["joint_speed_limit_deg_s"], out["joint_acc_limit_deg_s2"] = float(jl.max_vel_deg_s), float(jl.max_acc_deg_s2)
    sing_bad = {a: int(sum(not Arm(cfg, a).singularity_ok(qq) for qq in qs)) for a, qs in joints.items()}
    out["singular_poses"] = sing_bad
    out["min_abs_j3_deg"] = float(min(np.abs(qs[:, 2]).min() for qs in joints.values()))
    out["min_j5_from_0_180_deg"] = float(min(np.abs((qs[:, 4] + 90.0) % 180.0 - 90.0).min() for qs in joints.values()))
    out["max_condition"] = float(max(max(kin.conditioning(qq) for qq in qs) for qs in joints.values()))
    margin, obst, uncertified, steps = np.inf, np.inf, 0, 0
    for arm, path in paths.items():
        world, off = build_arm_world(cfg, arm), arm_offset(cfg, arm)
        margin = min(margin, min(b.distance(ref[arm] + off).min() for b in world.keepouts))
        # 2026-12-20: the real obstacles (not the depth limit, how deep a tool cuts, nor the arm's reach limits) need
        # obstacle_min_distance (10 mm)
        obst = min([obst] + [float(b.distance(ref[arm]).min()) for b in build_world(cfg, arm).keepouts
                             if b.name != "depth limit"])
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
    out["min_obstacle_distance"] = float(obst)
    out["obstacle_threshold"] = float(cfg.monitors.get("obstacle_min_distance", 0.0))
    out["ok"] = bool(sep.min() >= sep_th and shaft.min() >= cfg.monitors.shaft_min_distance and margin > 0
                     and obst >= out["obstacle_threshold"]
                     and ik_fail == 0 and out["joint_limit_margin_deg"] > 5.0 and uncertified == 0 and rcm_ok
                     and joint_ok and not any(sing_bad.values()))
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
        n = np.linalg.norm(u)              # user 2026-12-21: the 3D tip speed <= u_max (was per axis: up to sqrt(3) x)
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

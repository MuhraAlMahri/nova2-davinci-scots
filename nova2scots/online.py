"""
ONLINE joint SCOTS (user 2026-12-24: "maybe we can run everything online right?"; "build it all in the start so it
is fast"): no recorded plan. Every SCOTS step (timing.delta, 0.1 s) the collaborative planner's joint step
(coop pairs: joint, nova2scots/joint.py) reads both MEASURED tips (delay-predicted, as the runtime's SCOTS filter
sees them) and its certified move of both arms goes straight to the robots, through the same safety runtime (SCOTS
filter, monitors, supervisor) as a playback.

Startup: the reach controllers' tables (steps-to-go per target, joint.py) are built once and saved to
results/cache/joint/<task>_<hash>.npz, so no step waits for one (a table built later, e.g. after the arms drifted
from the nominal run, is counted: JointReach.late()). To find which tables a task needs, startup runs the task once
on the model (nominal, no robot); the run itself then decides every move again from the measured state.

Simulated arms and the fake controllers only: the real-arm path refuses it (simrun.execute).
"""

import copy
import queue
import threading
import time

import numpy as np

from . import config
from .geometry import arm_offset
from .plan import ARMS, plan_hash

CACHE = config.ROOT / "results" / "cache" / "joint"


class OnlineDriver:
    def __init__(self, cfg, task_name, controllers, log=print):
        self.cfg, self.task_name, self.ctrls, self.log = cfg, task_name, controllers, log
        task = copy.deepcopy(cfg.tasks[task_name])
        co = dict(task.get("coop") or {})
        if co.get("pairs") != "joint":
            raise ValueError(f"online: task {task_name} must plan with coop pairs: joint (it has {co.get('pairs')!r})")
        co["field_stride"] = 0                      # (the straight-line ranking: the joint step chooses the moves)
        task["coop"] = co
        self.task = task
        self.dt = float(cfg.timing.delta)
        self.done, self.error, self.result, self.t_done = False, None, None, None
        self.steps, self.wait_s, self.tips_log, self.planner = 0, [], [], None
        self.u = {a: np.zeros(3) for a in ARMS}
        self._in, self._out = queue.Queue(), queue.Queue()
        self._thread, self._started, self._k = None, False, -1
        self.gain = float(task.execute.gain)
        self.deadband = float(co.get("track_deadband", 0.5))
        self.corrections = 0

    # ------------------------------------------------------------------ startup
    def prepare(self):
        from .coop import CoopPlanner
        from .routes import build_routes
        CACHE.mkdir(parents=True, exist_ok=True)
        path = CACHE / f"{self.task_name}_{plan_hash(self.cfg, self.task_name)[:16]}.npz"
        t0 = time.monotonic()
        CoopPlanner.joint_shared = None
        routes, _ = build_routes(self.cfg, self.task, self.ctrls)
        P = CoopPlanner(self.cfg, self.task, self.ctrls, routes, lambda *x: None)
        J = P.joint
        J.keep_all()
        self.starts = {a: P.R[a].seg_from.copy() for a in ARMS}
        self.q0 = {a: P.arm[a].ik(self.starts[a] + P.off[a], P.arm[a].q_start) for a in ARMS}
        self.nominal_s = None
        if path.exists():
            n = J.load(path)
            src = f"loaded {n} tables from {path.name}"
        else:
            CoopPlanner.joint_shared = J             # the nominal run builds every table it needs into J
            try:
                routes, _ = build_routes(self.cfg, self.task, self.ctrls)
                _, rep = CoopPlanner(self.cfg, self.task, self.ctrls, routes, lambda *x: None).plan()
            finally:
                CoopPlanner.joint_shared = None
            self.nominal_s = rep["duration_s"]
            n = J.save(path)
            src = f"built {n} tables (nominal run {self.nominal_s} s on the model), saved to {path.name}"
        J.freeze()
        self.joint = J
        CoopPlanner.joint_shared = J                # the run's planner, set up now (not inside the first step)
        try:
            routes, self.route_info = build_routes(self.cfg, self.task, self.ctrls)
            self.planner = CoopPlanner(self.cfg, self.task, self.ctrls, routes, self.log)
        finally:
            CoopPlanner.joint_shared = None
        self.prepare_s = round(time.monotonic() - t0, 1)
        self.log(f"  online: {src} in {self.prepare_s} s")
        return {"tables": n, "source": src, "seconds": self.prepare_s, "path": str(path)}

    def start_plan(self):
        """What execute() needs before the run: the start tips (world = task frame) and joints."""
        from .coop import Params
        t_max = float(Params(self.cfg, self.task).max_s)
        out = {"t": np.array([0.0, t_max]), "source": "online", "report": {"backend": "online joint SCOTS"}}
        for a in ARMS:
            out[a] = np.array([self.starts[a], self.starts[a]])
            out[f"q_{a}"] = np.array([self.q0[a], self.q0[a]])
        return out

    # ------------------------------------------------------------------ the planner thread
    def _feedback(self, t, u, p_from):
        self._out.put(("u", (u, p_from)))
        m = self._in.get()
        return m

    def _run(self):
        try:
            P = self.planner
            paths, rep = P.plan(feedback=self._feedback)
            rep.update(self.route_info, ranking="online joint SCOTS")
            rep["joint_late_tables"] = self.joint.late()
            self.result = (paths, rep)
        except Exception as e:                       # (reported; the arms hold)
            self.error = f"{type(e).__name__}: {e}"
        finally:
            self._out.put(("end", None))

    def stop(self):
        if self._thread is not None and self._thread.is_alive():
            self._in.put(None)

    # ------------------------------------------------------------------ one runtime tick
    def command(self, now, tips):
        """tips: {arm: (tip in the task frame, delay-predicted; joints)}. Returns {arm: input} for this tick: a new
        joint SCOTS move at every SCOTS step (k delta), held in between (as the filter holds its input)."""
        k = int(np.floor(now / self.dt + 1e-6))
        if k <= self._k or self.done:
            return self.u
        self._k = k
        if not self._started:
            self._started = True
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()
        elif self._thread.is_alive():
            self.tips_log.append((now, {a: np.asarray(tips[a][0], float).copy() for a in ARMS}))
            self._in.put({a: (np.asarray(tips[a][0], float), np.asarray(tips[a][1], float)) for a in ARMS})
        t0 = time.monotonic()
        kind, u = self._out.get()
        self.wait_s.append(time.monotonic() - t0)
        if kind == "end":
            self.done, self.t_done = True, now
            self.u = {a: np.zeros(3) for a in ARMS}
        else:
            self.steps += 1
            u, p_from = u
            # tracking: SCOTS's moves are the reference (the model point this step's move starts at, p_from); a tip off it by more
            # than track_deadband (per axis) gets K (p_from - p_hat) added, which the runtime's SCOTS filter puts on
            # its certified input grid (as the playback's follower; 2026-12-24, tube online: without it a knife 0.75 mm
            # short of its stop, after the lag at the stop, left the gripper no way past)
            self.u = {}
            for a in ARMS:
                v = np.asarray(u[a], float).copy()
                if p_from is not None:
                    err = p_from[a] - np.asarray(tips[a][0], float)
                    if np.abs(err).max() > self.deadband:
                        v = v + self.gain * err
                        self.corrections += 1
                self.u[a] = v
        return self.u

    def executed_plan(self, controllers):
        """The moves the run decided (model points of each step), checked as a plan (plan.check), for the report."""
        from .plan import check
        if self.result is None:
            raise RuntimeError(f"online: no result ({self.error})")
        paths, rep = self.result
        checks, t, ref, joints = check(self.cfg, paths, controllers)
        w = np.array(self.wait_s) * 1000.0
        rep = dict(rep, checks=checks, task=self.task_name, backend="online joint SCOTS",
                   online={"steps": self.steps, "prepare_s": self.prepare_s, "track_corrections": self.corrections,
                           "step_ms": {"median": round(float(np.median(w)), 2), "p99": round(float(np.percentile(w, 99)), 2),
                                       "max": round(float(w.max()), 2), "over_delta": int((w > 1000 * self.dt).sum())},
                           "resyncs": rep.get("online_resyncs"), "late_tables": rep.get("joint_late_tables")})
        data = {"t": t, "right": ref["right"], "left": ref["left"], "q_right": joints["right"],
                "q_left": joints["left"], "right_nodes": paths["right"]["p"], "left_nodes": paths["left"]["p"],
                "right_node_t": paths["right"]["t"], "left_node_t": paths["left"]["t"], "report": rep,
                "source": "online"}
        return data


def offsets(cfg):
    return {a: arm_offset(cfg, a) for a in ARMS}

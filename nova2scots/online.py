"""
ONLINE joint SCOTS (user 2026-12-24: "maybe we can run everything online right?"; "build it all in the start so it
is fast"): no recorded plan. Every SCOTS step (timing.delta, 0.1 s) the collaborative planner's joint step
(coop pairs: joint, nova2scots/joint.py) reads both MEASURED tips (delay-predicted, as the runtime's SCOTS filter
sees them) and its certified move of both arms goes straight to the robots, as it is (no tracking term: the next
move is decided from where the tips are), through the runtime's SCOTS filter (monitors off unless --monitors).

Startup: the reach controllers' tables (steps-to-go per target, joint.py) are built once and saved to
results/cache/joint/<task>_<hash>.npz, so no step waits for one (a table built later, e.g. after the arms drifted
from the nominal run, is counted: JointReach.late()). To find which tables a task needs, startup runs the task once
on the model (nominal, no robot); the run itself then decides every move again from the measured state.

Runs on the simulated arms, the fake controllers and (2026-12-30, user: "let us just test it directly on the real
arms") the real-arm path (simrun.execute: every gate, the typed confirmation, the monitors on). The gripper's jaws
follow the planner's jaw opening at each step (jaw()).
"""

import copy
import queue
import threading
import time

import numpy as np

from . import config
from .geometry import arm_offset
from .plan import ARMS, plan_hash


def blas_one_thread():
    """(2026-12-30, wax_layers online, monitors on: 5 - 9 freshness holds per run, every one on the tick that sends the
    tips to the planner process, that tick 15 - 28 ms of a 15 ms deadline, the wait for the planner 0) numpy's OpenBLAS
    keeps a pool of worker threads per process (24 here); with the planner process busy in numpy they made the 50 Hz
    loop's pipe send to it 3.8 ms (max 7.8) instead of 0.09 (scratch_rcm bench, the same message), and on a loaded PC the
    tick went past its deadline. The arrays are small: one BLAS thread per process. (numpy loads OpenBLAS before this
    package, so OPENBLAS_NUM_THREADS would come too late: the library's own call.)"""
    import ctypes
    import glob
    import os
    for lib in glob.glob(os.path.join(os.path.dirname(np.__file__), os.pardir, "numpy.libs", "*openblas*")):
        try:
            L = ctypes.CDLL(lib)
        except OSError:
            continue
        for name in ("scipy_openblas_set_num_threads64_", "openblas_set_num_threads64_", "openblas_set_num_threads"):
            f = getattr(L, name, None)
            if f is not None:
                f(1)
                return True
    return False

CACHE = config.ROOT / "results" / "cache" / "joint"


class OnlineDriver:
    def __init__(self, cfg, task_name, controllers, log=print):
        self.cfg, self.task_name, self.ctrls, self.log = cfg, task_name, controllers, log
        task = copy.deepcopy(cfg.tasks[task_name])
        co = dict(task.get("coop") or {})
        if co.get("pairs") != "joint":
            raise ValueError(f"online: task {task_name} must plan with coop pairs: joint (it has {co.get('pairs')!r})")
        co["field_stride"] = 0                      # (the straight-line ranking: the joint step chooses the moves)
        co.setdefault("joint_gap_half", 2)          # the gap's target rectangle, +-2 cells (joint.py)
        co.setdefault("tie_direct", "cut")          # among equal table values: the move ending nearest the targets
        co.setdefault("target_tol", 0.5)            # mm per axis: an arm has arrived when its measured tip is in its
                                                    # target point's box (SCOTS's target set)
        task["coop"] = co
        self.task = task
        self.dt = float(cfg.timing.delta)
        self.done, self.error, self.result, self.t_done = False, None, None, None
        self.steps, self.wait_s, self.tips_log, self.planner, self.w_log = 0, [], [], None, []
        self.u = {a: np.zeros(3) for a in ARMS}
        self._in, self._out = queue.Queue(), queue.Queue()
        self._thread, self._started, self._k, self._pending = None, False, -1, False

    # ------------------------------------------------------------------ startup
    def prepare(self):
        from .coop import CoopPlanner
        from .routes import build_routes
        CACHE.mkdir(parents=True, exist_ok=True)
        t0 = time.monotonic()
        CoopPlanner.joint_shared = None
        routes, _ = build_routes(self.cfg, self.task, self.ctrls)
        P = CoopPlanner(self.cfg, self.task, self.ctrls, routes, lambda *x: None)
        J = P.joint
        path = CACHE / f"{self.task_name}_{plan_hash(self.cfg, self.task_name)[:16]}_{J.tag()}.npz"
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
            n_own = J.complete_own()                 # every target point x every mask, before the run (SCOTS)
            n = J.save(path)
            src = f"built {n} tables and masks (nominal run {self.nominal_s} s on the model; {n_own} own tables more: every target point x mask), saved to {path.name}"
        J.freeze()
        self.joint = J
        CoopPlanner.joint_shared = J                # the run's planner, set up now (not inside the first step)
        try:
            routes, self.route_info = build_routes(self.cfg, self.task, self.ctrls)
            self.planner = CoopPlanner(self.cfg, self.task, self.ctrls, routes, self.log)
        finally:
            CoopPlanner.joint_shared = None
        from . import memspec
        if memspec.enabled(self.cfg):               # SCOTS with memory: the run's planner picks only the moves the
            self.planner.mem = {a: memspec.load_or_synthesize(self.cfg, a, log=self.log) for a in ARMS}   # runtime takes
        self.prepare_s = round(time.monotonic() - t0, 1)
        self.log(f"  online: {src} in {self.prepare_s} s")
        self._fork()
        return {"tables": n, "source": src, "seconds": self.prepare_s, "path": str(path)}

    def start_plan(self):
        """What execute() needs before the run: the start tips (world = task frame) and joints."""
        from .coop import Params
        t_max = float(Params(self.cfg, self.task).max_s)
        out = {"t": np.array([0.0, t_max]), "source": "online", "report": {"backend": "online joint SCOTS"}}
        # (coop.edge_roll) the arms whose instrument rolls during the run (the real path commands their wrist per
        # joint target, simrun._real_path)
        out["roll_arms"] = sorted(self._roll_now()) if self.planner is not None else []
        for a in ARMS:
            out[a] = np.array([self.starts[a], self.starts[a]])
            out[f"q_{a}"] = np.array([self.q0[a], self.q0[a]])
        return out

    # ------------------------------------------------------------------ the planner thread
    def _feedback(self, t, u):
        self._out.put(("u", u))
        m = self._in.get()
        return m

    def _run(self):
        try:
            P = self.planner
            paths, rep = P.plan(feedback=self._feedback)
            rep.update(self.route_info, ranking="online joint SCOTS")
            rep["joint_late_tables"] = self.joint.late()
            rep["joint_reused_tables"] = self.joint.reused()
            self.result = (paths, rep)
        except Exception as e:                       # (reported; the arms hold)
            self.error = f"{type(e).__name__}: {e}"
        finally:
            self._out.put(("end", None))

    # ------------------------------------------------------------------ the planner process
    # (2026-12-30, wax_layers rehearsal: holds on the tick after the tips went to the planner, with the planner a
    # THREAD its Python work shared the interpreter lock with the 50 Hz loop) the planner runs in its own process,
    # forked at the end of prepare(), before the real-arm path opens its sockets and ROS nodes; safety.online.process
    # false: the thread, as before
    def _fork(self):
        import multiprocessing as mp
        blas_one_thread()               # both processes, from here on (prepare()'s table build keeps every core)
        self._proc = None
        if not bool((self.cfg.safety.get("online") or {}).get("process", True)):
            return
        self._conn, child = mp.Pipe()
        self._proc = mp.get_context("fork").Process(target=self._child, args=(child,), daemon=True)
        self._proc.start()
        child.close()

    def _jaw_now(self):
        P = self.planner
        return {a: float(P.R[a].jaw) for a in ARMS if any(w.jaw is not None for w in P.R[a].wps)}

    def _roll_now(self):
        """(coop.edge_roll) {arm: the knife instrument's roll, deg} as the planner holds it now."""
        P = self.planner
        return {a: float(P.R[a].roll) for a in ARMS if any(w.roll is not None for w in P.R[a].wps)}

    def _child(self, conn):
        import os
        blas_one_thread()
        try:
            if conn.recv() is None:
                return
            def feedback(t, u):
                conn.send(("u", {a: np.asarray(u[a], float) for a in ARMS}, (self._jaw_now(), self._roll_now())))
                return conn.recv()
            out = None
            try:
                P = self.planner
                paths, rep = P.plan(feedback=feedback)
                rep.update(self.route_info, ranking="online joint SCOTS")
                rep["joint_late_tables"] = self.joint.late()
                rep["joint_reused_tables"] = self.joint.reused()
                out = ("end", (paths, rep), None)
                conn.send(out)
            except Exception as e:
                if out is not None:                  # (the result did not pickle)
                    conn.send(("end", None, f"online: the planner's result could not be returned: {e}"))
                else:
                    conn.send(("end", None, f"{type(e).__name__}: {e}"))
        finally:
            os._exit(0)                              # (not the parent's exit handlers)

    def _alive(self):
        if self._proc is not None:
            return self._proc.is_alive() and not self.done
        return self._thread is not None and self._thread.is_alive()

    def stop(self):
        if self._proc is not None:
            if self._proc.is_alive():
                try:
                    self._conn.send(None)
                except OSError:
                    pass
                self._proc.join(timeout=2.0)
                if self._proc.is_alive():
                    self._proc.terminate()
            return
        if self._thread is not None and self._thread.is_alive():
            self._in.put(None)

    # ------------------------------------------------------------------ one runtime tick
    def prime(self):
        """Start the planner thread and take its first move (from the start state, no measurement), before the
        stream starts: the control ticks never wait for the planner's setup."""
        if not self._started:
            self._started = True
            # (2026-12-30, wax_layers rehearsal: 400 "deadline missed" holds) the planner thread's Python work held the
            # interpreter lock in 5 ms slices (sys.getswitchinterval) while a 50 Hz tick waited, its 15 ms deadline
            # missed at the step boundaries: switch every 0.5 ms, the tick gets the lock back within it
            import sys
            sys.setswitchinterval(min(sys.getswitchinterval(), 0.0005))
            if getattr(self, "_proc", None) is not None:
                self._conn.send("go")
            else:
                self._thread = threading.Thread(target=self._run, daemon=True)
                self._thread.start()
            self._take(0.0)
            self._k = 0

    def _take(self, now):
        t0 = time.monotonic()
        if getattr(self, "_proc", None) is not None:
            try:
                kind, u, extra = self._conn.recv()
            except EOFError:
                kind, u, extra = "end", None, "online: the planner process ended without a result"
            if kind == "end":
                self.result, self.error = u, extra
            else:
                self._jaw, self._roll = extra
        else:
            kind, u = self._out.get()
        self.wait_s.append(time.monotonic() - t0)
        if kind == "end":
            self.done, self.t_done = True, now
            self.u = {a: np.zeros(3) for a in ARMS}
        else:
            self.steps += 1
            self.u = {a: np.asarray(u[a], float).copy() for a in ARMS}     # SCOTS's move, as it is

    def command(self, now, tips):
        """tips: {arm: (tip in the task frame, delay-predicted; joints)}. Returns {arm: input} for this tick: a new
        joint SCOTS move at every SCOTS step (k delta), held in between (as the filter holds its input). The tips go
        to the planner safety.online.lead_ticks (3) ticks before each step (below).
        (2026-12-30, the monitors on: the planner's step, 8 - 17 ms, inside a control tick missed the 15 ms loop
        deadline, freshness -> HOLD.) One control tick before step k the tips, predicted to k delta with the move
        being applied, go to the planner thread; it decides while the ticks go on, and at k delta its move is
        there: the decision is the one from the tips at k delta, as before, and no tick waits for it."""
        if not self._started:
            self.prime()
        if self.done:
            return self.u
        tick = 1.0 / float(self.cfg.timing.stream_hz)
        t_next = (self._k + 1) * self.dt
        # (2026-12-30, wax_layers rehearsal: 50 holds left, all at step boundaries: a wax step took > 1 tick) the tips
        # go online.lead_ticks ticks ahead (default 3, 60 ms), predicted to k delta with the move being applied
        lead = int((self.cfg.safety.get("online") or {}).get("lead_ticks", 3))
        if not self._pending and now >= t_next - lead * tick - 1e-6 and self._alive():
            ahead = max(0.0, t_next - now)
            x = {a: np.asarray(tips[a][0], float) + ahead * self.u[a] for a in ARMS}
            if self.tips_log:               # the disturbance of the last step: w = (x+ - x - dt u) / dt, per axis
                x0 = self.tips_log[-1][1]
                self.w_log.append([np.abs(x[a] - x0[a] - self.dt * self.u[a]).max() / self.dt for a in ARMS])
            self.tips_log.append((t_next, x))
            msg = {a: (x[a], np.asarray(tips[a][1], float)) for a in ARMS}
            if getattr(self, "_proc", None) is not None:
                self._conn.send(msg)
            else:
                self._in.put(msg)
            self._pending = True
        if self._pending and now >= t_next - 1e-6:
            self._take(now)
            self._k += 1
            self._pending = False
        elif not self._pending and (self._conn.poll() if getattr(self, "_proc", None) is not None
                                    else (not self._thread.is_alive() and self._out.qsize())):
            self._take(now)                 # (the planner ended: its "end")
        return self.u

    def roll(self):
        """(coop.edge_roll) {arm: instrument roll deg} the planner holds now, for the knife (its blade's sharp edge
        turned into each cut; nova2scots/arm.py ROLL_DEG)."""
        if getattr(self, "_proc", None) is not None:
            r = getattr(self, "_roll", None)
            return dict(r) if r is not None else (self._roll_now() if self.planner is not None else {})
        return self._roll_now() if self.planner is not None else {}

    def jaw(self):
        """{arm: jaw opening %} the planner holds now, for the arms whose route opens / closes jaws (the gripper)."""
        if getattr(self, "_proc", None) is not None:
            return dict(getattr(self, "_jaw", None) or self._jaw_now())   # (as the planner process sent it)
        P = self.planner
        if P is None:
            return {}
        return self._jaw_now()

    def disturbance(self):
        """Measured w per arm (mm/s, largest axis): median, p99, max over the steps."""
        W = np.array(self.w_log).reshape(-1, len(ARMS))
        if not len(W):
            return None
        return {a: {"median": round(float(np.median(W[:, i])), 2), "p99": round(float(np.percentile(W[:, i], 99)), 2),
                    "max": round(float(W[:, i].max()), 2)} for i, a in enumerate(ARMS)}

    def executed_plan(self, controllers):
        """The moves the run decided (model points of each step), checked as a plan (plan.check), for the report."""
        from .plan import check
        if self.result is None:
            raise RuntimeError(f"online: no result ({self.error})")
        paths, rep = self.result
        checks, t, ref, joints = check(self.cfg, paths, controllers)
        w = np.array(self.wait_s) * 1000.0
        rep = dict(rep, checks=checks, task=self.task_name, backend="online joint SCOTS",
                   online={"steps": self.steps, "prepare_s": self.prepare_s,
                           "step_ms": {"median": round(float(np.median(w)), 2), "p99": round(float(np.percentile(w, 99)), 2),
                                       "max": round(float(w.max()), 2), "over_delta": int((w > 1000 * self.dt).sum())},
                           "late_tables": rep.get("joint_late_tables"), "reused_tables": rep.get("joint_reused_tables"),
                           "disturbance_mm_s": self.disturbance()})
        data = {"t": t, "right": ref["right"], "left": ref["left"], "q_right": joints["right"],
                "q_left": joints["left"], "right_nodes": paths["right"]["p"], "left_nodes": paths["left"]["p"],
                "right_node_t": paths["right"]["t"], "left_node_t": paths["left"]["t"], "report": rep,
                "source": "online"}
        for a in ARMS:                      # the jaw opening the planner set at each step (video: the tube held)
            if "jaw" in paths[a]:
                data[f"{a}_jaw"] = np.asarray(paths[a]["jaw"], float)
        return data


def offsets(cfg):
    return {a: arm_offset(cfg, a) for a in ARMS}

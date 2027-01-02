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


def _online_task(cfg, task_name):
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
    return task


class OnlineDriver:
    def __init__(self, cfg, task_name, controllers, log=print):
        self.cfg, self.task_name, self.ctrls, self.log = cfg, task_name, controllers, log
        self.task = _online_task(cfg, task_name)
        # tasks.<t>.turn (nova2scots/turn.py): two phases on one stream, the arm's wrist turning between them
        self.turn, self.on_phase, self.turn_log = None, None, {}
        self.phases = [(cfg, self.task, controllers)]
        if cfg.tasks[task_name].get("turn"):
            from . import synthesis, turn
            arm, c1, c2 = turn.phase_configs(cfg, task_name)
            c2_ctrl = dict(controllers)
            c2_ctrl[arm], info = synthesis.load_or_synthesize(c2, arm, "numpy", log=log)
            log(f"  turn: the {arm} arm's phase-2 safety controller (held blade): {info['source']}, "
                f"{int(c2_ctrl[arm].domain.sum())} certified cells")
            self.phases = [(c1, _online_task(c1, task_name), controllers), (c2, _online_task(c2, task_name), c2_ctrl)]
            self.turn = turn.Turn(c1, c2, task_name, arm, log=log)
            from .geometry import build_arm_world
            self.turn.world2 = build_arm_world(c2, arm)     # (the runtime's speed zones after the turn, built now)
        self.dt = float(cfg.timing.delta)
        self.done, self.error, self.result, self.t_done = False, None, None, None
        self.steps, self.wait_s, self.tips_log, self.planner, self.w_log = 0, [], [], None, []
        self.u = {a: np.zeros(3) for a in ARMS}
        self._in, self._out = queue.Queue(), queue.Queue()
        self._thread, self._started, self._k, self._pending = None, False, -1, False

    # ------------------------------------------------------------------ startup
    def _prepare_phase(self, cfg, task, ctrls, tag=""):
        """The planner of one phase (the whole task without a turn) with its reach tables: (planner, tables, route info,
        starts, start joints, how the tables came, number of tables, cache path)."""
        from .coop import CoopPlanner
        from .routes import build_routes
        CoopPlanner.joint_shared = None
        routes, _ = build_routes(cfg, task, ctrls)
        P = CoopPlanner(cfg, task, ctrls, routes, lambda *x: None)
        J = P.joint
        path = CACHE / f"{self.task_name}{tag}_{plan_hash(cfg, self.task_name)[:16]}_{J.tag()}.npz"
        J.keep_all()
        starts = {a: P.R[a].seg_from.copy() for a in ARMS}
        q0 = {a: P.arm[a].ik(starts[a] + P.off[a], P.arm[a].q_start) for a in ARMS}
        if path.exists():
            n = J.load(path)
            src = f"loaded {n} tables from {path.name}"
        else:
            CoopPlanner.joint_shared = J             # the nominal run builds every table it needs into J
            try:
                routes, _ = build_routes(cfg, task, ctrls)
                _, rep = CoopPlanner(cfg, task, ctrls, routes, lambda *x: None).plan()
            finally:
                CoopPlanner.joint_shared = None
            self.nominal_s = (self.nominal_s or 0.0) + rep["duration_s"]
            n_own = J.complete_own()                 # every target point x every mask, before the run (SCOTS)
            n = J.save(path)
            src = f"built {n} tables and masks (nominal run {rep['duration_s']} s on the model; {n_own} own tables more: every target point x mask), saved to {path.name}"
        J.freeze()
        CoopPlanner.joint_shared = J                # the run's planner, set up now (not inside the first step)
        try:
            routes, info = build_routes(cfg, task, ctrls)
            planner = CoopPlanner(cfg, task, ctrls, routes, self.log)
        finally:
            CoopPlanner.joint_shared = None
        from . import memspec
        if memspec.enabled(cfg):                    # SCOTS with memory: the run's planner picks only the moves the
            planner.mem = {a: memspec.load_or_synthesize(cfg, a, log=self.log) for a in ARMS}   # runtime takes
        return planner, J, info, starts, q0, src, n, path

    def prepare(self):
        CACHE.mkdir(parents=True, exist_ok=True)
        t0 = time.monotonic()
        self.nominal_s = None
        self.planners, self.joints, srcs, ns = [], [], [], 0
        for i, (cfg, task, ctrls) in enumerate(self.phases):
            P, J, info, starts, q0, src, n, path = self._prepare_phase(cfg, task, ctrls, f"_p{i + 1}" if self.turn else "")
            self.planners.append(P)
            self.joints.append(J)
            srcs.append(src if len(self.phases) == 1 else f"phase {i + 1}: {src}")
            ns += n
            if i == 0:
                self.starts, self.q0, self.route_info, self.planner, self.joint = starts, q0, info, P, J
            else:
                self.route_info = dict(self.route_info, **{f"phase{i + 1}": info})
        src = "; ".join(srcs)
        self.prepare_s = round(time.monotonic() - t0, 1)
        self.log(f"  online: {src} in {self.prepare_s} s")
        self._fork()
        return {"tables": ns, "source": src, "seconds": self.prepare_s, "path": str(path)}

    def start_plan(self):
        """What execute() needs before the run: the start tips (world = task frame) and joints."""
        from .coop import Params
        t_max = sum(float(Params(c, t).max_s) for c, t, _ in self.phases)
        if self.turn is not None:
            t_max += self.turn.steps * self.dt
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
            if self.turn is not None:
                raise ValueError("online: a task with a wrist turn runs its planner in its own process (safety.online.process)")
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
            info = {"now": None}
            def feedback(t, u):
                conn.send(("u", {a: np.asarray(u[a], float) for a in ARMS}, (self._jaw_now(), self._roll_now()),
                           info["now"]))
                info["now"] = None
                return conn.recv()
            out = None
            try:
                results = []
                for i, P in enumerate(self.planners):
                    self.planner = P
                    if i:                              # the turn: both arms hold, the wrist turns (turn.py), then
                        zero = {a: np.zeros(3) for a in ARMS}       # phase 2 from where the tips are
                        for j in range(1, self.turn.steps + 1):
                            info["now"] = {"turn": j / self.turn.steps}
                            if feedback(None, zero) is None:
                                raise RuntimeError("coop online: stopped by the runtime during the wrist turn")
                        info["now"] = {"phase": i + 1}
                    paths, rep = P.plan(feedback=feedback)
                    rep["joint_late_tables"] = self.joints[i].late()
                    rep["joint_reused_tables"] = self.joints[i].reused()
                    results.append((paths, rep))
                paths, rep = results[0] if len(results) == 1 else self._merge(results)
                rep.update(self.route_info, ranking="online joint SCOTS")
                out = ("end", (paths, rep) if len(results) == 1 else (paths, rep, results), None, None)
                conn.send(out)
            except Exception as e:
                if out is not None:                  # (the result did not pickle)
                    conn.send(("end", None, f"online: the planner's result could not be returned: {e}", None))
                else:
                    conn.send(("end", None, f"{type(e).__name__}: {e}", None))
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
                kind, u, extra, note = self._conn.recv()
            except EOFError:
                kind, u, extra, note = "end", None, "online: the planner process ended without a result", None
            if kind == "end":
                self.result, self.error = u, extra
            else:
                self._jaw, self._roll = extra
                if note:
                    self._turn_note(now, note)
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
        if self.turn is not None:
            self._turn_tick(now)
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

    # ------------------------------------------------------------------ the wrist turn (turn.py), this process
    def _turn_note(self, now, note):
        if "turn" in note:                  # this step's move (0) brings the turn to note["turn"] by its end
            st = getattr(self, "_turn_s", None)
            s0 = st[2] if st is not None else 0.0          # (from where the last step brought it)
            self._turn_s = (now, s0, float(note["turn"]))
            self.turn_log.setdefault("t0", now)
        elif "phase" in note:               # the turn is over: the arm's phase-2 safety controller in the filter
            from . import rcm
            rcm.set_blade(self.turn.arm, self.turn.R(1.0))
            self._turn_s = None
            self.turn_log["t1"] = now
            if self.on_phase is not None:
                self.on_phase(int(note["phase"]), now)
            self.log(f"  t = {now:.1f} s: the {self.turn.arm} wrist turned ({self.turn.wrist_end_deg} deg); phase "
                     f"{note['phase']}: its held-blade safety controller")

    def turn_tick(self, now):
        """The turned blade for this tick, in this process (simrun calls it before the tick reads the robots, so the
        measured state and the monitors see the same orientation)."""
        self._turn_tick(now)

    def _turn_tick(self, now):
        st = getattr(self, "_turn_s", None)
        if st is None:
            return
        from . import rcm
        t0, s0, s1 = st
        rcm.set_blade(self.turn.arm, self.turn.R(s0 + (s1 - s0) * min(1.0, max(0.0, (now - t0) / self.dt))))

    def phase_parts(self):
        """[(cfg, controllers, paths)] of each phase (turn tasks), else None."""
        if self.turn is None or self.result is None or len(self.result) < 3:
            return None
        return [(c, k, r[0]) for (c, _, k), r in zip(self.phases, self.result[2])]

    def _merge(self, results):
        """The phases' paths and reports as one run: phase 1, the turn (both tips held), phase 2."""
        (p1, r1), (p2, r2) = results
        N = self.turn.steps
        paths = {}
        for a in ARMS:
            A, B = p1[a], p2[a]
            pp = np.vstack([A["p"], np.repeat(A["p"][-1:], N, axis=0), B["p"][1:]])
            d = {"p": pp, "u": np.vstack([A["u"].reshape(-1, 3), np.zeros((N, 3)), B["u"].reshape(-1, 3)]),
                 "t": np.arange(len(pp)) * self.dt}
            if "jaw" in A or "jaw" in B:
                ja = np.asarray(A.get("jaw", np.zeros(len(A["p"]))), float)
                jb = np.asarray(B.get("jaw", np.full(len(B["p"]), ja[-1])), float)
                d["jaw"] = np.concatenate([ja, np.repeat(ja[-1:], N), jb[1:]])
            paths[a] = d
        rep = dict(r2)
        rep["phase1"] = {k: v for k, v in r1.items() if k != "events"}
        rep["phase1_events"] = r1.get("events", [])
        rep["steps"] = int(r1.get("steps", 0)) + N + int(r2.get("steps", 0))
        rep["duration_s"] = round((len(paths["right"]["p"]) - 1) * self.dt, 1)
        rep["turn"] = {"arm": self.turn.arm, "at": self.turn.at.tolist(), "steps": N,
                       "t_start_s": round(len(p1["right"]["p"]) * self.dt - self.dt, 1),
                       "wrist_end_deg": self.turn.wrist_end_deg}
        rep["joint_late_tables"] = [r1.get("joint_late_tables"), r2.get("joint_late_tables")]
        rep["joint_reused_tables"] = [r1.get("joint_reused_tables"), r2.get("joint_reused_tables")]
        return paths, rep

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
        paths, rep = self.result[:2]
        parts = self.phase_parts()
        if parts is None:
            checks, t, ref, joints = check(self.cfg, paths, controllers)
        else:                               # each phase with its own setup and controllers, then as one run
            from .plan import reference
            outs = [check(c, pth, k) for c, k, pth in parts]
            checks = merge_checks([o[0] for o in outs])
            checks["duration_s"] = float(paths["right"]["t"][-1])
            checks["phases"] = [o[0] for o in outs]
            t, ref = reference(paths)
            joints = {}
            for a in ARMS:
                q1, q2 = outs[0][3][a], outs[1][3][a]
                mid = max(0, len(t) - len(q1) - len(q2))
                joints[a] = np.vstack([q1, np.repeat(q1[-1:], mid, axis=0), q2])[:len(t)]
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


def merge_checks(outs):
    """plan.check results of consecutive phases as one: the worst of each figure."""
    out = dict(outs[0])
    for o in outs[1:]:
        for k, v in o.items():
            w = out.get(k)
            if isinstance(v, bool) or isinstance(w, bool):
                out[k] = bool(w) and bool(v)
            elif isinstance(v, (int, float)) and isinstance(w, (int, float)):
                if k.startswith("min_") or "margin" in k:
                    out[k] = min(w, v)
                elif k in ("ik_failures", "uncertified_substeps", "substeps", "duration_s"):
                    out[k] = w + v
                elif k.startswith(("peak", "max")):
                    out[k] = max(w, v)
            elif isinstance(v, dict) and isinstance(w, dict):
                out[k] = {a: max(w.get(a, -np.inf), x) if isinstance(x, (int, float)) else x for a, x in v.items()}
            elif k not in out:
                out[k] = v
    return out


def offsets(cfg):
    return {a: arm_offset(cfg, a) for a in ARMS}

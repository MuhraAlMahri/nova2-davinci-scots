"""
The runtime loop: operator -> SCOTS filter -> robot, watched by the monitors and the supervisor.

Every stream tick (1/stream_hz): read both arms, run all monitors, update each arm's supervisor,
command the robot. Every delta: run the SCOTS filter on the delay-predicted tip p_hat (the input is
then held for delta, as in the abstraction).

Mode actions per arm:
    NOMINAL / DEGRADED   certified input nearest u_N (DEGRADED: also capped)
    BACKUP_RETRACT       certified input nearest (0, 0, +v_retract), capped at v_retract, until the
                         tip is above the slow zone, the retract is blocked, or 5 s; outside the
                         domain (no certificate) a plain +z retract (assumption ledger: free space above)
    BACKUP_HOLD/RECOVERY hold (nothing streamed; the position-controlled Dobot holds)

SCOTS with memory (joint_limits.memory, nova2scots/memspec.py, user 2026-12-30): the filter's certified set depends on
the last certified velocity too (one input step per axis from it), the streamed velocity ramps from the last to the
new one over the step's commands (as in the abstraction), decisions are taken only every delta, and a hold brakes
through certified inputs toward 0 (uncertified one-step braking outside the certificate) before nothing is streamed.

Copied from rob8501_safe_teleop/safe_teleop/runtime.py (this group, 2026-11); adapted: robot state carries the measured wrist angles (tip and shaft use them), the wrist monitor, per-arm geometry, the feedback-age monitor and
(two-arm plans) the schedule monitor.
"""

import time

import numpy as np

from . import memspec
from . import monitors as mon
from .arm import Arm
from .config import derived
from .geometry import arm_offset, build_arm_world
from .safety_filter import BoundaryHysteresis, filter_command
from .supervisor import Mode, Supervisor

RETRACT_TIMEOUT = 5.0


class ArmState:
    def __init__(self, cfg, name, ctrl):
        self.name, self.ctrl = name, ctrl
        self.arm = Arm(cfg, name)
        self.world = build_arm_world(cfg, name)
        self.offset = arm_offset(cfg, name)
        self.predictor = mon.Predictor(cfg.timing.tau)
        self.supervisor = Supervisor(cfg, name)
        self.u = None
        self.u_sent = None                                         # the smoothed velocity last streamed
        self.ramp_u, self.ramp_v = Ramp(), Ramp()                 # filter.smoothing.ramp: tip and pivot velocity
        self.v = None                                              # rcm: certified sideways velocity of the pivot
        self.l = np.zeros(2)                                       # rcm: measured shaft offset at the pivot
        self.next_decision = 0.0
        self.u_last, self.u_from = np.zeros(3), np.zeros(3)         # memory: the step's ramp (last -> new certified)
        self.v_last, self.v_from = np.zeros(2), np.zeros(2)         # memory: the same for the pivot's correction
        self.k_cmd = 0
        self.l_hat = None
        self.p_pred = None
        self.results = {}
        self.retract_since = None
        self.filter = None
        f = cfg.get("filter") or {}
        self.hysteresis = (BoundaryHysteresis(f.get("release_distance", 10.0), f.get("deadband", 1.0))
                           if f.get("hysteresis", True) else None)


def separation_only(results):
    """True when every failing monitor at HOLD level or above is the tip separation (nothing else holds the arm)."""
    from .monitors import Response
    bad = [r for r in results if not r.ok and r.response >= Response.HOLD]
    return bool(bad) and all(r.name == "tip_separation" for r in bad)


def smooth_step(u, u_prev, dt, time_constant, max_dev):
    """One step of the stream smoothing: u (the certified velocity) low-passed from u_prev, clipped to u +- max_dev
    per axis. u None (hold) passes through. Returns the velocity to stream."""
    if u is None:
        return None
    u = np.asarray(u, float)
    if u_prev is None or time_constant <= 0.0 or max_dev <= 0.0:
        return u.copy()
    s = u_prev + min(1.0, dt / time_constant) * (u - u_prev)
    return u + np.clip(s - u, -max_dev, max_dev)


class Ramp:
    """The stream ramp (filter.smoothing.ramp, 2027-01-01, user: joint acceleration <= 360 deg/s^2 within every 20 ms
    command, "yes"): a new certified velocity is reached over the step's n commands, linearly from the velocity last
    streamed (the k-th command: from + k / n (u - from)), never more than max_dev per axis away from the certified
    velocity (the certificate's execution error, as the low-pass). With the certified velocities one input step apart
    at most (the planner's coop.du_max 2.5 mm/s, the pivot's eta_u 2.5 mm/s), the ramp is never clipped: 0.8 * 2.5 =
    2 = max_dev. A hold (None) passes through at once."""
    def __init__(self):
        self.sent = self.frm = self.to = None
        self.k = 0

    def __call__(self, u, n, max_dev):
        if u is None:
            self.sent = self.to = None
            return None
        u = np.asarray(u, float)
        if self.to is None or not np.array_equal(u, self.to):     # a new certified velocity: from what is streamed
            self.frm = self.sent.copy() if self.sent is not None else np.zeros_like(u)
            self.to, self.k = u.copy(), 0
        self.k += 1
        s = self.frm + min(self.k, n) / n * (u - self.frm)
        self.sent = u + np.clip(s - u, -max_dev, max_dev) if max_dev > 0.0 else u.copy()
        return self.sent


class Runtime:
    def smoothed(self, a):
        sm = self.cfg.filter.get("smoothing") or {}
        if sm.get("ramp", False):
            a.u_sent = a.ramp_u(a.u, self.n_cmd, float(sm.get("max_dev", 0.0)))
            return a.u_sent
        a.u_sent = smooth_step(a.u, a.u_sent, self.dt, float(sm.get("time_constant", 0.0)), float(sm.get("max_dev", 0.0)))
        return a.u_sent

    def __init__(self, cfg, controllers, robot, teleop, camera=None, force=None, sponge_at_synthesis=None,
                 norm_cap=None):
        """teleop(now) -> {arm: TeleopSample}; camera(now) -> (stamp, (cx, cy, top) or None);
        force(now) -> newtons or None. norm_cap: the robot I/O's 3D tip-speed cap (fake controllers and real arms):
        the filter then takes only certified inputs at most that fast, so none is slowed down after it."""
        self.cfg, self.robot = cfg, robot
        self.norm_cap = norm_cap
        self.teleop, self.camera, self.force = teleop, camera, force
        self.arms = {a: ArmState(cfg, a, c) for a, c in controllers.items()}
        self.memory = memspec.enabled(cfg)
        self.n_cmd = memspec.n_commands(cfg)
        if self.memory:                                  # SCOTS with memory: the filter sees (cell, last velocity)
            for name, a in self.arms.items():
                a.mem = memspec.load_or_synthesize(cfg, name)
                a.ctrl = memspec.View(a.mem, a.ctrl, a)
        # remote centre of motion (task_setups/rcm): the lateral controller (shaft offset at the pivot <= 5 mm), shared
        # by both arms (the same specification under each robot id)
        self.lateral = None
        if any(a.arm.pivot is not None for a in self.arms.values()):
            from .rcm import Lateral
            self.lateral = Lateral(cfg)
            self.lateral_allowed, self.lateral_domain, _ = self.lateral.synthesize()
            self.lateral_gain = float(cfg.rcm.lateral.get("gain", 5.0))
            self.mem_lateral = memspec.lateral(cfg) if self.memory else None
        self.dt = 1.0 / cfg.timing.stream_hz
        self.delta = cfg.timing.delta
        top = cfg.task.sponge.top_z
        self.retract_z = top + max(derived(cfg, a).slow_zone_height for a in ("right", "left")) + 10.0
        self.sponge_synth = sponge_at_synthesis or (*cfg.task.sponge.center_xy, top)
        self.last_tick = 0.0
        self.log = []
        self.injected_tick_duration = None    # fault injection: pretend the last tick took this long
        self.gate_results = []
        # results set from outside the loop and kept until cleared (e.g. simrun's progress / stuck monitor, ROB8501
        # L16 slide 38: persistent intervention must lead to a revised task, not an endless wait)
        self.external_results = []
        # Simulated time: the deadline monitor sees 0 compute time (unless injected) so results do not
        # depend on this PC's load; the real compute time is still logged (compute_s). False on hardware.
        self.simulated_time = True
        # --no-sponge-setup (the very first motion, sponge setup removed): the setup's sensor checks (load-cell force, camera /
        # sponge drift) are off for that run only; every keep-out and every other monitor stays on
        self.setup_checks = True
        # no monitors (online joint SCOTS, user 2026-12-24: "remove the monitors"): no monitor result reaches the
        # supervisor and no two-arm gate; what reaches the robots is SCOTS's move through the SCOTS filter alone
        self.monitors_off = False

    def tick(self, now):
        t_start = time.perf_counter()
        cfg = self.cfg
        states = self.robot.state()
        teleop = self.teleop(now) or {}
        cam_stamp, sponge = self.camera(now) if self.camera else (now, None)
        f = self.force(now) if self.force else None
        if self.injected_tick_duration is not None:
            tick_duration = self.injected_tick_duration
        else:
            tick_duration = 0.0 if self.simulated_time else self.last_tick
        p_hats = {name: a.predictor.predict(states[name][0], now) for name, a in self.arms.items()}
        # two-arm and shared monitors (world frame). Two-arm checks use the delay-predicted tips (the
        # motion still in flight) and the current commands (braking distance at the closing speed).
        shared = [mon.force(f, cfg), mon.camera(now, cam_stamp, sponge, self.sponge_synth, cfg)] if self.setup_checks else []
        if len(self.arms) == 2:
            R, L = self.arms["right"], self.arms["left"]
            pr, pl = p_hats["right"] - R.offset, p_hats["left"] - L.offset
            ahead_r, ahead_l = p_hats["right"] - states["right"][0], p_hats["left"] - states["left"][0]
            sr = [s - R.offset + ahead_r for s in R.arm.shaft(states["right"][1], states["right"][3])]
            sl = [s - L.offset + ahead_l for s in L.arm.shaft(states["left"][1], states["left"][3])]
            ur = R.u if R.u is not None else np.zeros(3)
            ul = L.u if L.u is not None else np.zeros(3)
            shared += [mon.tip_separation(pr, pl, cfg, ur, ul), mon.shafts(sr, sl, cfg, ur, ul)]
        shared += self.gate_results               # a command refused by last tick's gate -> HOLD now
        shared += self.external_results
        self.gate_results = []
        pending = []
        for name, a in self.arms.items():
            p_meas, q, _, theta = states[name]
            sample = teleop.get(name)
            decision = now >= a.next_decision - 1e-9
            p_hat = p_hats[name]
            if decision:
                a.results["domain"] = mon.domain(a.ctrl, p_hat)
                if a.p_pred is not None:
                    a.results["residual"] = mon.residual(p_hat, a.p_pred, cfg)
            fresh = mon.freshness(now, sample.stamp if sample else None, tick_duration, cfg)
            results = shared + list(a.results.values()) + [fresh, mon.wrist(theta, cfg, a.arm.wrist(q)),
                                                            mon.feedback(self.robot.now() - states[name][2], cfg)]
            l_hat = None
            if a.arm.pivot is not None:                  # rcm: shaft offset at the pivot, from the joints, delay-predicted
                a.l = a.arm.pivot.lateral(q)
                l_hat = a.l + cfg.timing.tau * (a.v if a.v is not None else 0.0)
                results.append(mon.rcm_lateral(l_hat, cfg, self.lateral, self.lateral_domain))
            if sample is not None and getattr(sample, "ref", None) is not None:
                results.append(mon.schedule(p_meas, sample.ref, cfg))
            health = getattr(self.robot, "health_monitors", None)        # live I/O: robot status, wrist read-back age
            if health is not None:
                results += health(name, now)
            in_slow = a.world.cap_at(p_hat) < a.world.free_cap
            retract_done = False
            if a.supervisor.mode == Mode.BACKUP_RETRACT:
                a.retract_since = now if a.retract_since is None else a.retract_since
                blocked = a.filter is not None and a.u is None          # no certified upward input here
                retract_done = p_hat[2] >= self.retract_z or blocked or now - a.retract_since > RETRACT_TIMEOUT
            else:
                a.retract_since = None
            if self.monitors_off:
                results = []                # (online joint SCOTS, user 2026-12-24: "remove the monitors")
            before = a.supervisor.mode
            d = a.supervisor.update(now, results, sample.seq if sample else None, in_slow, retract_done)
            changed = d.mode != before
            if decision or (changed and not self.memory):       # memory: a new input only at a step boundary
                a.filter = None
                if d.mode in (Mode.NOMINAL, Mode.DEGRADED):
                    uN = sample.u if sample else np.zeros(3)
                    if np.all(np.isfinite(uN)) and np.all(np.isfinite(p_hat)):
                        sm = cfg.filter.get("smoothing") or {}
                        smooth = ((a.u_sent, float(sm.du)) if sm.get("ramp", False) and sm.get("du") else None)
                        a.filter = filter_command(a.ctrl, p_hat, uN, d.cap, a.hysteresis, self.norm_cap, smooth)
                        a.u = a.filter.u                  # None -> hold; the domain monitor reports it
                    else:
                        a.u = None                        # a NaN command or state: hold (never "the nearest" input)
                elif d.mode == Mode.BACKUP_RETRACT:
                    if a.hysteresis is not None:
                        a.hysteresis.reset()
                    v = cfg.speed_zones.backup_retract
                    if a.ctrl.in_domain(p_hat):
                        a.filter = filter_command(a.ctrl, p_hat, [0.0, 0.0, v], cap=v, norm_cap=self.norm_cap)
                        a.u = a.filter.u
                        if a.u is not None and a.u[2] <= 0.0:
                            a.u = None              # a retract never moves down (toward the sponge): hold instead
                    else:
                        a.u = np.array([0.0, 0.0, v]) if p_hat[2] < self.retract_z else None
                elif d.mode == Mode.BACKUP_HOLD and len(self.arms) == 2 and separation_only(results):
                    # Separation retreat: held ONLY because the tips are too close (e.g. after a fault drove them
                    # together). Holding forever would never clear it, so move slowly straight away from the other
                    # tip, with a certified input of this arm's SCOTS controller; the predictive gate below still
                    # checks it (it lets through only commands that open the gap).
                    other = next(o for o in self.arms if o != name)
                    away = (p_hat - a.offset) - (p_hats[other] - self.arms[other].offset)
                    n = float(np.linalg.norm(away))
                    a.u = None
                    if n > 1e-6 and a.ctrl.in_domain(p_hat):
                        v = cfg.speed_zones.backup_retract
                        a.filter = filter_command(a.ctrl, p_hat, away / n * v, cap=v, norm_cap=self.norm_cap)
                        if a.filter.u is not None and float(a.filter.u @ (away / n)) > 0.0:
                            a.u = a.filter.u
                else:
                    a.u = None
                if decision:
                    a.next_decision = now + self.delta
            a.l_hat = l_hat
            if l_hat is not None and self.memory and decision:   # memory: certified from (offset, last correction)
                cand = self.mem_lateral.safe_inputs(l_hat, a.v_last) if a.u is not None else np.empty((0, 2))
                a.v = (cand[int(np.argmin(np.linalg.norm(cand + self.lateral_gain * l_hat, axis=1)))]
                       if len(cand) else None)
            elif l_hat is not None and not self.memory and (decision or changed):  # rcm: the sideways correction, certified, held for delta
                a.v = (self.lateral_pick(l_hat, a.v) if a.u is not None else None)
            pending.append((name, a, d, decision, sample, p_meas, p_hat, results))
        if len(self.arms) == 2 and not self.monitors_off:
            # Predictive gate: check the two-arm monitors WITH the commands about to be sent. Without it
            # the first command after a recovery is sent before any monitor sees it, and repeated
            # recoveries ratchet the tips together.
            ur = R.u if R.u is not None else np.zeros(3)
            ul = L.u if L.u is not None else np.zeros(3)
            gate = [mon.tip_separation(pr, pl, cfg, ur, ul), mon.shafts(sr, sl, cfg, ur, ul)]
            opening = float((pr - pl) @ (ur - ul)) > 0.0            # the commands move the tips apart
            if not gate[0].ok and gate[1].ok and opening and float(np.linalg.norm(ur) + np.linalg.norm(ul)) > 0:
                gate = gate[1:]                                    # too close but separating: let the retreat through
            if not all(g.ok for g in gate):
                for _, a, *_ in pending:
                    a.u = None
                self.gate_results = [g for g in gate if not g.ok]
        for name, a, d, decision, sample, p_meas, p_hat, results in pending:
            states_name = states[name]
            if self.memory:
                if decision:
                    self.memory_step(a, p_hat)
                a.k_cmd += 1
                su = memspec.ramp(a.u_from, a.u_last, a.k_cmd, self.n_cmd)
                sv = memspec.ramp(a.v_from, a.v_last, a.k_cmd, self.n_cmd)
                at_rest = not (np.any(a.u_from) or np.any(a.u_last) or np.any(a.v_from) or np.any(a.v_last))
                send = None if (at_rest and a.u is None) else su        # hold at rest: nothing streamed
                if a.arm.pivot is not None:
                    self.robot.command(name, send, self.dt, pivot_v=sv if send is not None else None)
                else:
                    self.robot.command(name, send, self.dt)
                a.predictor.record(now, su if send is not None else np.zeros(3), self.dt)
            else:
                if decision:
                    a.p_pred = p_hat + self.delta * (a.u if a.u is not None else 0.0)
                if a.arm.pivot is not None:
                    self.robot.command(name, self.smoothed(a), self.dt, pivot_v=self.pivot_stream(a))
                else:
                    self.robot.command(name, self.smoothed(a), self.dt)
                a.predictor.record(now, a.u if a.u is not None else np.zeros(3), self.dt)
            failed = [r.name for r in results if not r.ok]
            self.log.append(dict(t=now, arm=name, mode=d.mode.value, p=p_meas.copy(), p_hat=p_hat.copy(),
                                 q=np.array(states_name[1], float), theta=np.array(states_name[3], float),
                                 uN=(sample.u.copy() if sample else np.zeros(3)),
                                 u=(a.u.copy() if a.u is not None else np.full(3, np.nan)),
                                 modified=bool(a.filter.modified) if (a.filter is not None and decision) else False,
                                 decision=decision, n_safe=a.filter.n_safe if a.filter is not None else 0,
                                 failed=",".join(failed), force=f if f is not None else np.nan,
                                 compute_s=self.last_tick,
                                 **({"l": a.l.copy(), "v": (a.v.copy() if a.v is not None else np.full(2, np.nan))}
                                    if a.arm.pivot is not None else {}),
                                 **{f"m_{r.name}": r.value for r in results}))
        self.robot.advance(self.dt)
        self.last_tick = time.perf_counter() - t_start
        return self.log[-len(self.arms):]

    def lateral_pick(self, l_hat, v_prev):
        """The certified sideways velocity nearest -gain * l_hat; with filter.smoothing.ramp, among those one input
        step per axis from the last while there are any (as the planner's coop.du_max for the tip)."""
        sm = self.cfg.filter.get("smoothing") or {}
        if not sm.get("ramp", False) or v_prev is None:
            return self.lateral.filter(self.lateral_allowed, l_hat, -self.lateral_gain * l_hat)
        c = self.lateral.cell(l_hat)
        if c is None or not self.lateral_allowed[c].any():
            return None
        cand = self.lateral.inputs[self.lateral_allowed[c]]
        near = np.all(np.abs(cand - v_prev) <= float(self.cfg.rcm.lateral.eta_u) + 1e-9, axis=1)
        if near.any():
            cand = cand[near]
        return cand[int(np.argmin(np.linalg.norm(cand + self.lateral_gain * l_hat, axis=1)))]

    def pivot_stream(self, a):
        """The pivot's sideways velocity streamed this command (the certified one, ramped with filter.smoothing.ramp)."""
        v = a.v if a.u is not None else None
        sm = self.cfg.filter.get("smoothing") or {}
        if not sm.get("ramp", False):
            return v
        return a.ramp_v(v, self.n_cmd, float(sm.get("max_dev", 0.0)))

    def memory_step(self, a, p_hat):
        """Memory, at a step boundary: a hold brakes (certified input nearest 0, else one input step per axis toward 0,
        uncertified), then the step's ramp is set: last -> new certified velocity, over n_cmd commands."""
        if a.u is None and np.any(a.u_last):
            cand = a.ctrl.safe_inputs(p_hat)
            a.u = (cand[int(np.argmin(np.linalg.norm(cand, axis=1) + 1e-6 * np.linalg.norm(cand - a.u_last, axis=1)))]
                   if len(cand) else memspec.brake(a.u_last, a.mem.ueta))
        if a.arm.pivot is not None and a.v is None and np.any(a.v_last):
            cand = self.mem_lateral.safe_inputs(a.l_hat, a.v_last) if a.l_hat is not None else np.empty((0, 2))
            a.v = (cand[int(np.argmin(np.linalg.norm(cand, axis=1)))] if len(cand)
                   else memspec.brake(a.v_last, self.mem_lateral.ueta))
        if a.u is not None:            # (an uncertified backup move, e.g. the plain +z retract outside the domain: one
            s = a.mem.ueta             # input step per axis from the last velocity at most, as every certified one)
            a.u = a.u_last + np.clip(np.asarray(a.u, float) - a.u_last, -s, s)
        a.u_from, a.u_last = a.u_last, (np.asarray(a.u, float).copy() if a.u is not None else np.zeros(3))
        a.v_from, a.v_last = a.v_last, (np.asarray(a.v, float).copy() if a.v is not None else np.zeros(2))
        a.k_cmd = 0
        a.p_pred = p_hat + self.delta * (a.u_from + memspec.ramp_fraction(self.cfg) * (a.u_last - a.u_from))

    def transitions(self):
        return {name: a.supervisor.transitions for name, a in self.arms.items()}

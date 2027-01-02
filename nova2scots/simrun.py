"""
Run a checked two-arm plan through the safety runtime (SCOTS filter, monitors, predictive gate, supervisor) on
the fake Nova 2 controllers (real-time ServoJ stream over the robot protocol, dry run: no real arm) or on the
simulated tip plants (offline, faster than real time), and evaluate it.

    result = execute(cfg, plan, controllers, robot="fake")
    summary = evaluate(cfg, plan, result)
"""

import gc
import itertools
import os
import time
from types import SimpleNamespace

import numpy as np

from . import geometry
from .arm import Arm
from .clearance import clearances
from .config import tip_error
from .geometry import arm_offset, base_pose
from .plan import ARMS, PlanOperator
from .robot_io import DryRunRobot, HardwareRobot
from .runtime import Runtime

END_DWELL = 1.0          # s, a fault run continues this long after it finished and recovered (the end state is judged at rest)


STUCK_END_S = 20.0         # s: after a stuck detection the run ends once both arms hold, at the latest after this
WRIST_TURN_TOL_DEG = 2.0   # deg: a wrist this close to its held pose does not turn (the height rule does not apply)
WRIST_CLEAR_Z = 80.0       # mm: both tips at least this high before the wrists bend to / from a held pose (T8)


def settle_mm(cfg, task_name="swap"):
    """"Arrived": tip within this of the plan's end point. The SCOTS filter picks inputs on the eta_u grid, so a
    per-axis error below eta_u / (2 gain) gives a zero input and the arm stops there: up to sqrt(3) x that."""
    return float(np.sqrt(3.0) * cfg.grid.eta_u / (2.0 * cfg.tasks[task_name].execute.gain))


class PlanClock:
    """One schedule clock for both arms. The plan's space-time separation holds only while both arms are on
    schedule, so the clock stops while either arm is not NOMINAL / DEGRADED (hold, retract, recovery) and slows
    linearly with the COMBINED deviation of both tips from their plan points: rate 1 up to
    monitors.schedule_max_dev, 0 at tasks.<task>.execute.schedule_pause_dev (= the plan's tip-tip slack), so the
    schedule never advances while the two deviations together could use up the slack. A non-finite deviation stops
    it. Coordination, not safety: the monitors stay the safety net."""

    def __init__(self, cfg, task):
        self.s, self.rate = 0.0, 1.0
        self.frozen = False               # T4 hold (nova2scots/disturbance.py): the schedule stops, the arms hold;
        self.hold_gain, self.ramp_s = 1.0, 0.5   # it slows to 0 (and back up on resume) over ramp_s: no hard stop
        self.slow, self.pause = float(cfg.monitors.schedule_max_dev), float(task.execute.schedule_pause_dev)
        if not self.pause > self.slow:
            raise ValueError("tasks.<task>.execute.schedule_pause_dev must exceed monitors.schedule_max_dev")

    def update(self, modes, deviations, dt, unsupported=False):
        """unsupported: the knife is about to move in the sponge and the gripper is not at its press (support_gate):
        the schedule stands still until it is."""
        dev = float(np.sum(deviations)) if len(deviations) else 0.0
        step = dt / self.ramp_s
        self.hold_gain = max(0.0, self.hold_gain - step) if self.frozen else min(1.0, self.hold_gain + step)
        if any(m not in ("NOMINAL", "DEGRADED") for m in modes) or not np.isfinite(dev) or unsupported:
            self.rate = 0.0
        else:
            self.rate = self.hold_gain * float(np.clip((self.pause - dev) / (self.pause - self.slow), 0.0, 1.0))
        self.s += self.rate * dt
        return self.s


def support_gate(cfg, task, plan_t, plan):
    """tasks.<task>.execute.support_dev (T11, user 2026-12-01: "only cut with gripper support"): a function
    (plan time, gripper deviation mm) -> True when the knife's plan point moves inside the sponge within the next
    0.3 s while the gripper's tip is farther than support_dev from its own plan point. None when not configured."""
    lim = task.execute.get("support_dev")
    knife = next((a for a in ARMS if cfg.arms[a].get("instrument") == "knife"), None)
    if lim is None or knife is None:
        return None, None
    sp = cfg.task.sponge
    c, h = np.asarray(sp.center_xy, float), np.asarray(sp.size_xy, float) / 2
    t, P = np.asarray(plan_t, float), np.asarray(plan[knife], float)
    inside = (np.all(np.abs(P[:, :2] - c) <= h + 1e-6, axis=1) & (P[:, 2] <= float(sp.top_z) + 1e-6))
    moving = np.r_[np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-6, False]
    need = inside & (moving | np.r_[False, moving[:-1]])
    gripper = next(a for a in ARMS if a != knife)

    def unsupported(s, dev):
        i, j = np.searchsorted(t, s, side="right") - 1, np.searchsorted(t, s + 0.3, side="right")
        return bool(need[max(i, 0):max(j, i + 1)].any()) and not dev <= float(lim)
    return unsupported, gripper


def cap_deviation(cfg, norm_capped=True):
    """Largest per-axis difference between a certified grid input the runtime can request (every grid input with
    |u_i| <= the follower's limit max(min(plan u_max, cap), eta_u), see execute) and what robot_io executes after
    scaling it down to the tip-speed cap. The safety certificate covers execution errors up to w_max per axis, so this
    must be <= w_max. norm_capped (2026-12-20, the runtime's filter with norm_cap = the cap, as execute and run_live
    run it): the filter only takes inputs at most the cap fast, so none is scaled down: 0."""
    if norm_capped:
        return 0.0
    cap, step = float(cfg.safety.hardware_speed_cap), float(cfg.grid.eta_u)
    u_req = max(min(float(cfg.tasks.swap.plan.u_max), cap), step)     # the follower's per-axis limit (execute)
    k = int(np.floor(u_req / step + 1e-9))
    worst = 0.0
    for g in itertools.product([i * step for i in range(-k, k + 1)], repeat=3):   # every requestable grid input
        g = np.asarray(g)
        n = np.linalg.norm(g)
        if n > cap:
            worst = max(worst, float(np.max(np.abs(g - g * cap / n))))
    return worst


def plan_peak_speed(plan):
    """Fastest 3D tip speed (mm/s) anywhere in the plan's references."""
    t = np.asarray(plan["t"], float)
    return max(float(np.max(np.linalg.norm(np.gradient(np.asarray(plan[a], float), t, axis=0), axis=1))) for a in ARMS)


KEEP_APART_BAND = 15.0   # mm above the tip-separation threshold where the plan follower stops closing in on the other tip


def keep_apart(tips_world, out, engage_mm):
    """Plan-follower coordination (not safety): when the two tips are closer than engage_mm, remove from each arm's
    nominal command the component toward the other tip, so an arm off its schedule (e.g. after a fault) returns
    sideways instead of straight into the other arm, where the two-arm gate would hold it forever. The normal plan
    keeps the tips farther apart, so it is unaffected."""
    d = tips_world["left"] - tips_world["right"]
    n = float(np.linalg.norm(d))
    if not n < engage_mm or n < 1e-6:
        return
    e = d / n                                               # right -> left
    for a, toward in (("right", e), ("left", -e)):
        u = np.asarray(out[a].u, float)
        c = float(u @ toward)
        if c > 0:
            out[a].u = u - c * toward


def time_scale(cfg, task_name, robot, plan=None):
    """Run-time stretch of the plan: on the fake controllers (and the real arms) robot_io caps every tip command at
    safety.hardware_speed_cap (the 3D tip speed), so BOTH schedules are stretched by the same factor (paths and
    relative timing unchanged, so the space-time avoidance still holds): the plan's fastest tip speed (user 2026-12-20: no headroom; was x 1.2
    for the position feedback) must fit under the cap. Without the plan: the worst case, sqrt(3) u_max."""
    if robot == "sim":
        return 1.0
    peak = plan_peak_speed(plan) if plan is not None else np.sqrt(3.0) * cfg.tasks[task_name].plan.u_max
    s = peak / float(cfg.safety.hardware_speed_cap)     # user 2026-12-20: no 1.2 headroom, the plan runs at its 30 mm/s
    return 1.0 if s <= 1.0 + 1e-6 else s          # (numerical gradient noise must not stretch a plan that fits)


def execute(cfg, plan, controllers, robot="fake", task_name="swap", faults=(), log=print, confirmation="",
            goto=False, no_sponge_setup=False, disturbance=None, home_after=False, start_only=False, online=None):
    """plan: {"t", "right", "left" (world refs, 50 Hz), "q_right", "q_left" (joints along the plan)}.
    robot: "sim" (simulated tip plants), "fake" (fake Nova 2 controllers, test harness), "hardware" (the REAL arms:
    every gate, the typed confirmation, live wrist read-back) or "rehearsal" (the real path on the fake controllers).
    faults: nova2scots.faults.Fault list in run time (faults.scenario(cfg, name, time_scale(...))), empty = nominal;
    never on the real-arm path. goto: first move both arms slowly to the plan start (nova2scots/hardware.py).
    disturbance: nova2scots.disturbance.Disturbance (T4): hold on the first press, then resume on the moved scene.
    home_after: real-arm path only (hardware / rehearsal): when the task FINISHED, move both arms slowly back to the home
    pose (arms.<arm>.start_joints_deg, nova2's teleop start) along the model-checked goto path (user 2026-11-27)."""
    if online is not None and robot not in ("sim", "fake", "hardware", "rehearsal"):
        raise PermissionError(f"online joint SCOTS: unknown robot {robot!r}")
    if online is not None and robot in ("hardware", "rehearsal") and not getattr(online, "monitors", False):
        raise PermissionError("online joint SCOTS on the real-arm path runs with the runtime monitors on")
    if faults and robot in ("hardware", "rehearsal"):
        raise PermissionError("fault injection is for the simulated arms and the fake controllers only")
    from . import faults as fl
    task = cfg.tasks[task_name]
    ex, pl = task.execute, task.plan
    faults = list(faults)
    starts = {a: plan[a][0] for a in ARMS}
    hz = cfg.timing.stream_hz
    clock_now = {"t": 0.0}
    fake = base = wrist = instr = None
    late, error, finished_since = 0, None, None
    progress = {"s": 0.0, "t": 0.0, "stuck": None}       # the progress (stuck) monitor, see below
    truth, plan_s = [], []
    keep_wrists = False
    try:                                                    # everything after the fake start: never leak the process
        if robot == "fake":
            from .fake import FakeControllers
            fake = FakeControllers(cfg, {a: plan[f"q_{a}"][0] for a in ARMS}).__enter__()
            base = HardwareRobot(cfg, list(ARMS), fake=True)
        elif robot in ("hardware", "rehearsal"):
            base, fake, wrist, instr = _real_path(cfg, plan, robot, confirmation, goto, log)
            if start_only:
                # --start-only (user 2026-12-10: "not the full task, just move the end effector to the initial
                # position"): the wrists are at the task's held pose and both arms at the plan start; nothing is
                # streamed. The arms hold there and the wrists STAY at the held pose (not returned to straight).
                log("  start only: both arms stand at the plan start, wrists at the task's pose; the task is NOT run")
                keep_wrists = True
                return None
        else:
            base = DryRunRobot(cfg, {a: starts[a] + arm_offset(cfg, a) for a in ARMS})
        scale = time_scale(cfg, task_name, robot, plan)
        rob = fl.FaultyRobot(base, faults, lambda: clock_now["t"]) if faults else base
        if robot != "sim":
            # Ask for at least one input-grid step per axis: the SCOTS filter snaps requests to its certified grid
            # (eta_u), so smaller requests round to 0 and the arm would not move. robot_io then scales the certified
            # input down to the tip-speed cap; cap_deviation() proves that slowing down stays within w_max.
            # 2026-12-20 (user: "make the safety accept the 30 mm/s"): the filter takes only certified inputs at most
            # the cap fast (Runtime norm_cap), so robot_io never slows one down (deviation 0 at any cap).
            u_max = max(min(pl.u_max, float(cfg.safety.hardware_speed_cap)), float(cfg.grid.eta_u))
            dev = cap_deviation(cfg)
            if dev > float(cfg.model.w_max) + 1e-9:
                raise PermissionError(f"tip-speed cap {cfg.safety.hardware_speed_cap:g} mm/s slows certified inputs by "
                                      f"up to {dev:.1f} mm/s per axis > w_max {cfg.model.w_max:g}: not covered")
        else:
            # user 2026-12-21: the 30 mm/s cap in simulation too (it was the fake / real arms only): the follower asks
            # for at most the cap per axis, the filter takes only certified inputs at most the cap fast (3D)
            u_max = max(min(pl.u_max, float(cfg.safety.hardware_speed_cap)), float(cfg.grid.eta_u))
        t = np.asarray(plan["t"]) * scale
        lead = cfg.timing.tau if ex.lookahead else 0.0
        ops = {a: PlanOperator(t, plan[a], arm_offset(cfg, a), ex.gain, u_max, ex.settle, lead=lead,
                               arrived=settle_mm(cfg, task_name)) for a in ARMS}
        offsets = {a: arm_offset(cfg, a) for a in ARMS}
        clock = PlanClock(cfg, task)
        unsupported, gripper_arm = support_gate(cfg, task, t, plan) if online is None else (None, None)
        seq = {"n": 0}
        dev = {a: 0.0 for a in ARMS}
        from . import monitors as mon
        from . import tools
        sep_engage = (tools.threshold(cfg) + 2.0 * float(cfg.instrument.shaft_radius)      # (on the tip-to-tip distance)
                      + mon.prediction_margin(cfg) + KEEP_APART_BAND)

        def nominal(now):
            seq["n"] += 1
            stall = fl.stall_seconds(faults, now)
            if stall and robot != "sim":
                time.sleep(stall)                           # a real slow tick (the runtime times its own ticks)
            states = rob.state()
            out = {}
            if online is not None:          # online joint SCOTS: the move from the MEASURED tips (SCOTS's closed
                # loop reads the state; the delay-predicted tip runs ahead by u (timing.tau - the arm's real delay),
                # ~1 mm at 7.5 mm/s, and an arm "arrived" that far short of its point, tube_cut online)
                tips = {a: (np.asarray(states[a][0], float) - offsets[a], states[a][1]) for a in ARMS}
                u_on = online.command(now, tips)
                for a in ARMS:
                    out[a] = SimpleNamespace(u=np.asarray(u_on[a], float).copy(), stamp=now, seq=seq["n"], ref=None)
                return out          # (no keep_apart: the move is SCOTS's own, certified for both arms together)
            for a in ARMS:
                ref = ops[a].reference(clock.s)[0]
                dev[a] = float(np.linalg.norm(states[a][0] - ref))
                out[a] = SimpleNamespace(u=ops[a].command(states[a][0], clock.s, clock.rate), stamp=now, seq=seq["n"], ref=ref)
            keep_apart({a: states[a][0] - offsets[a] for a in ARMS}, out, sep_engage)
            if faults:
                u = fl.command_faults(faults, now, states, offsets, {a: out[a].u for a in ARMS}, u_max, cfg)
                for a in ARMS:
                    out[a].u = u[a]
            return out

        rt = Runtime(cfg, controllers, rob, nominal,
                     norm_cap=float(cfg.safety.hardware_speed_cap))   # every robot, sim included (user 2026-12-21)
        if online is not None and getattr(online, "turn", None) is not None:
            # (tasks.<t>.turn, nova2scots/turn.py) after the wrist turn: the arm's phase-2 safety controller (held
            # blade) in the SCOTS filter, its speed zones from the phase-2 setup, deciding at once
            def _on_phase(k, now, rt=rt):
                _, _, ctrl2 = online.phases[k - 1]
                st = rt.arms[online.turn.arm]
                st.ctrl, st.world = ctrl2[online.turn.arm], online.turn.world2
                st.next_decision = now
                if st.hysteresis is not None:
                    st.hysteresis.reset()
            online.on_phase = _on_phase
        rt.simulated_time = robot == "sim"
        rt.monitors_off = online is not None and not getattr(online, "monitors", False)
        rt.setup_checks = not no_sponge_setup
        t_last_fault = max((f.t1 for f in faults), default=0.0)
        max_s = max(t[-1] + ex.settle, t_last_fault) + 0.5 + (40.0 if faults else 6.0)   # 6 s of slack: a brief hold must not end the run before the task (and the way home) is done
        if online is not None:
            max_s = float(t[-1]) + 6.0
        steps = int(round(max_s * hz))
        dist, extra = disturbance, 0                        # T4: ticks added for the hold and the shift tail
        # 13 progress (ROB8501 L16 slide 38, "a filter can keep a robot stuck"): the shared plan clock has not advanced
        # for monitors.stuck_max_s while the task is unfinished (and no operator hold, T4) -> BACKUP for both arms:
        # retract up (certified inputs only), hold, and END the task instead of waiting forever
        stuck_s = float(cfg.monitors.get("stuck_max_s") or 0.0) if online is None else 0.0
        # (online: no plan clock; the planner's own stuck rule elects the right of way, and a planner that gives up
        # ends the run holding)
        plan_used = plan
        target = {"fake": "to the fake Nova 2 controllers in real time", "sim": "to the simulated arms",
                  "hardware": "to the REAL ARMS in real time", "rehearsal": "REHEARSAL of the real path, fake controllers"}
        log(f"  streaming {target[robot]}: "
            f"plan {t[-1] + ex.settle:.1f} s" + (f" (plan x{scale:.1f}: hardware tip-speed cap {cfg.safety.hardware_speed_cap:g} mm/s)"
                                                if scale > 1 else "") + (f", at most {max_s:.0f} s with the faults" if faults else ""))
        # No garbage-collector pauses inside the 50 Hz loop: a full collection over earlier runs' data took > 15 ms (a
        # missed deadline -> HOLD) at the same point of every batch. Collect now, pause the collector until the end.
        gc.collect()
        if online is not None:
            online.prime()                                  # the planner's first move before the stream starts
        gc.disable()
        t_wall = time.monotonic()
        k = k_prev = 0
        try:
            while k < steps + extra:
                now = k / hz
                clock_now["t"] = now
                injected = (fl.stall_seconds(faults, now) or None) if robot == "sim" else None
                if robot != "sim":
                    lateness = time.monotonic() - (t_wall + now)
                    if lateness < 0:
                        time.sleep(-lateness)
                    elif lateness > 1.0 / hz:               # behind by a whole tick or more: skip to the current tick
                        late += 1                           # (no burst of catch-up commands), and a tick this late is
                        k = int((time.monotonic() - t_wall) * hz)   # a missed deadline for the freshness monitor
                        now = k / hz
                        clock_now["t"] = now
                        injected = max(lateness, rt.last_tick)
                rt.injected_tick_duration = injected
                if online is not None:                      # (coop.edge_roll) the knife's roll as the planner holds it:
                    from .arm import set_roll                   # every Arm here (the simulated read-back, the real path's
                    for a, r_ in online.roll().items():         # wrist per joint target, the monitors) has it
                        set_roll(a, r_)
                if instr is not None and online is not None:   # online: the jaws as the planner holds them now
                    for a, j in online.jaw().items():
                        instr.set(a, jaw=j)
                elif instr is not None:                     # T8: the jaw opening along the plan (plan-clock time)
                    for a in ARMS:
                        if f"{a}_jaw" in plan_used:
                            instr.set(a, jaw=float(np.interp(clock.s / scale, np.asarray(plan_used[f"{a}_node_t"]),
                                                             np.asarray(plan_used[f"{a}_jaw"]))))
                if dist is not None:
                    ev = dist.poll(now, clock.s, t[-1])
                    if ev == "hold":
                        clock.frozen = True
                        log(f"  t = {now:.1f} s: HOLD (sponge move signalled): both arms hold their plan point; "
                            + ("move the sponge, then press Enter again" if dist.keyboard else "the simulated operator moves the sponge"))
                    elif ev == "resume":
                        for a in ARMS:                      # the moved scene's safety controllers and speed zones
                            st = rt.arms[a]
                            st.ctrl, st.world = dist.controllers[a], geometry.build_arm_world(dist.cfg, a)
                            st.next_decision = now
                            if st.hysteresis is not None:
                                st.hysteresis.reset()
                        plan_used = dist.plan
                        t = np.asarray(plan_used["t"]) * scale
                        for a in ARMS:
                            ops[a] = PlanOperator(t, plan_used[a], offsets[a], ex.gain, u_max, ex.settle, lead=lead,
                                                  arrived=settle_mm(cfg, task_name))
                        clock.frozen = False
                        extra = int(round((now - dist.t_hold) * hz)) + int(round((t[-1] - np.asarray(plan["t"])[-1] * scale) * hz))
                        if robot == "hardware":             # L17 belief: a known slide by hand (prediction step)
                            from .belief import SpongeBelief
                            bel = SpongeBelief.load(cfg)
                            bel.predict((*dist.shift_xy, 0.0), cfg.belief.sigma_move, note="T4: slid by hand")
                            bel.save()
                        log(f"  t = {now:.1f} s: RESUME on the moved scene (shift {dist.shift_xy} mm): moved-scene "
                            "controllers, the rest of the swap, then both tips follow the sponge")
                    elif ev == "timeout":
                        log(f"  t = {now:.1f} s: no second press within {dist.hold_max_s:g} s: the run ends holding")
                        break
                    if dist.state == "hold":
                        extra = int(round((now - dist.t_hold) * hz)) + 1
                if online is not None and getattr(online, "turn", None) is not None:
                    online.turn_tick(now)                   # (a mid-run wrist turn: this tick's blade, before the reads)
                rt.tick(now)
                if faults:
                    truth.append(base.state())              # the arms' TRUE state (the runtime may see a faulted one)
                plan_s.append(clock.s)
                clock.update([rt.arms[a].supervisor.mode.value for a in ARMS], list(dev.values()), (k - k_prev + 1) / hz,
                             unsupported=bool(unsupported and unsupported(clock.s, dev[gripper_arm])))
                if stuck_s and progress["stuck"] is None:
                    operator_hold = dist is not None and dist.state == "hold"
                    # (progress = at least 0.25 s of plan time: a clock creeping at the edge of its pause threshold,
                    # under 1.25 % of real time, is stuck too; found by the stuck test at 30 mm/s, 2026-12-11)
                    if clock.s > progress["s"] + 0.25 or operator_hold or all(op.done for op in ops.values()):
                        progress["s"], progress["t"] = clock.s, now
                    elif now - progress["t"] >= stuck_s:
                        progress["stuck"] = now
                        rt.external_results = [mon._result(
                            "progress", True, now - progress["t"], stuck_s, mon.Response.BACKUP,
                            "no plan progress: retract, hold and end the task")]
                        log(f"  t = {now:.1f} s: STUCK - no plan progress for {now - progress['t']:.1f} s "
                            f"(modes {[rt.arms[a].supervisor.mode.value for a in ARMS]}): both arms retract, hold, the task ends")
                if progress["stuck"] is not None:
                    held = all(rt.arms[a].supervisor.mode.value == "BACKUP_HOLD" for a in ARMS)
                    progress["held_since"] = (progress.get("held_since") or now) if held else None
                    if (held and now - progress["held_since"] >= 1.0) or now - progress["stuck"] > STUCK_END_S:
                        break                               # both held (and at rest) for 1 s: the task ends here
                k_prev = k + 1
                k += 1
                recovered = all(rt.arms[a].supervisor.mode.value in ("NOMINAL", "DEGRADED") for a in ARMS)
                finished = (((online.done and now >= online.t_done + ex.settle) if online is not None
                             else all(op.done for op in ops.values()))
                            and now >= t_last_fault and recovered
                            and (dist is None or dist.state != "hold"))
                finished_since = (finished_since if finished_since is not None else now) if finished else None
                if finished and (not faults or now - finished_since >= END_DWELL):
                    break                                   # (a run that never recovers stops at max_s, holding)
            # (2026-12-31, rope_cut online on the real arms: the knife stayed at z 76 after the task, so the next task
            # refused to bend the wrists) online runs have no plan operators driving the arms, ops[a].done stays False:
            # the online planner's own end decides (and only a planner that ended without an error)
            task_done = ((online.done and online.error is None) if online is not None
                         else all(op.done for op in ops.values()))
            if home_after and robot in ("hardware", "rehearsal") and not task_done:
                log("  task NOT finished: --home-after skipped, the arms hold where they are (scripts/go_home.py)")
            if home_after and robot in ("hardware", "rehearsal") and task_done:
                from . import hardware
                log("  task finished: back to the home pose (raised above the plate), slow and model-checked")
                try:
                    hardware.goto_start(cfg, base, hardware.home_joints(cfg, ARMS), log=log, label="the home pose")
                except RuntimeError as e:
                    if "refused" not in str(e):
                        raise
                    # (2026-12-31, rope_cut on the real arms: no planned way home cleared every limit from the task's end)
                    log(f"  {str(e).splitlines()[0]}: back the way the run came instead")
                    hardware.home_by_reverse(cfg, base, instr if robot == "hardware" else None,
                                             list(online.jaw()) if online is not None else [], log=log)
        except Exception as e:                              # reported in the summary / fault table, never hidden
            error = f"{type(e).__name__}: {e}"
            log(f"  ERROR during streaming: {error}")
            if not faults:
                raise
    finally:
        gc.enable()
        if online is not None:
            online.stop()
        if robot != "sim" and base is not None:
            base.stop()
        if instr is not None and not keep_wrists:          # wrists back to straight, jaws closed (arms stopped)
            try:
                instr.close()
            except Exception as e:                         # never hide the run's own error behind this one
                log(f"  instruments: could not return the wrists to straight: {e}")
        if wrist is not None:
            wrist.close()
        if fake:
            fake.__exit__(None, None, None)
        if online is not None and getattr(online, "turn", None) is not None:
            from . import rcm
            rcm.clear_blade()                              # (the turned wrist: this process's arm models as set up)
    return SimpleNamespace(turn=(dict(online.turn_log, cfg=online.phases[-1][0])
                                 if online is not None and getattr(online, "turn", None) is not None else None),
                           log=rt.log, transitions=rt.transitions(), sent=getattr(base, "sent", []), scale=scale,
                           wrist_sent=getattr(base, "wrist_sent", []),
                           feedback=base.feedback_log() if hasattr(base, "feedback_log") else None,
                           t_plan=t, robot=robot, late_ticks=late, wall_s=time.monotonic() - t_wall,
                           ref={a: plan_used[a] for a in ARMS}, plan_s=np.array(plan_s), faults=faults, error=error,
                           jaw={a: (np.asarray(plan_used[f"{a}_node_t"], float) * scale, np.asarray(plan_used[f"{a}_jaw"], float))
                                for a in ARMS if f"{a}_jaw" in plan_used},
                           disturbance=disturbance, stuck_at=progress["stuck"],
                           truth=truth, final_modes={a: rt.arms[a].supervisor.mode.value for a in ARMS},
                           rejected=getattr(base, "rejected", {}), replies=getattr(base, "replies", {}), no_sponge_setup=no_sponge_setup)


def _real_path(cfg, plan, robot, confirmation, goto, log):
    """Connect the real-arm path (the REAL arms, or its rehearsal on the fake controllers): wrist read-back,
    HardwareRobot with every gate, the pre-flight at the plan start (or the checked slow move there)."""
    from . import hardware, live
    from .fake import FakeControllers, IPS
    fake = None
    if robot == "rehearsal":
        # with goto: like the lab after nova2's "Go to start" (the teleop start pose); without: already at the plan start
        start = {a: (cfg.arms[a].start_joints_deg if goto else plan[f"q_{a}"][0]) for a in ARMS}
        if goto and cfg.get("rehearsal_start"):                     # --rehearse-from-lab: the lab arms' real pose
            start = {a: cfg.rehearsal_start[a] for a in ARMS}
        fake = FakeControllers(cfg, start).__enter__()
        for ip in IPS.values():                            # REHEARSAL HARNESS: the operator does this in nova2
            live_enable(ip)
        log("  [rehearsal] fake controllers enabled by the harness (on the lab arms: the operator, in nova2)")
    conflicts, warnings = hardware.other_programs({a: cfg.arms[a].ip for a in ARMS})
    for w in warnings:
        log(f"  note: {w}")
    if conflicts:
        if robot == "hardware":
            raise PermissionError("Hardware motion refused, other programs use the arms / instruments:\n    "
                                  + "\n    ".join(conflicts))
        for c in conflicts:
            log(f"  [rehearsal] on the real arms this would be REFUSED: {c}")
    if robot == "hardware":
        from .fake_wrist import FAKE_ROS_DOMAIN
        if os.environ.get("ROS_DOMAIN_ID") == FAKE_ROS_DOMAIN:
            raise PermissionError(f"Hardware motion refused: ROS_DOMAIN_ID is the fake wrist's domain ({FAKE_ROS_DOMAIN})")
    wrist = live.WristReader(ARMS)
    base = cmd = None
    try:
        if not wrist.available:
            raise RuntimeError(f"wrist read-back unavailable: {wrist.error}")
        if robot == "hardware":
            # command the instruments first (straight, jaws closed): in wrist_mode full the fork's nodes publish the
            # read-back only while something commands them
            from .instrument_cmd import InstrumentCommander
            cmd = InstrumentCommander(ARMS, log=log)
        deadline = time.monotonic() + 5.0
        while any(wrist.theta[a] is None or not wrist.calibration[a] for a in ARMS) and time.monotonic() < deadline:
            time.sleep(0.05)
        missing = [a for a in ARMS if wrist.theta[a] is None or not wrist.calibration[a]]
        if missing:
            raise RuntimeError(f"no wrist read-back / calibration from {missing}: start the fork's gripper node for each "
                               "of them in wrist_mode full (ros2 run davinci_instrument_control <right|left>_gripper_node "
                               "--ros-args -p wrist_mode:=full)")
        if robot == "hardware" and any('"fake": true' in (wrist.calibration[a] or "").replace(" ", "").replace(
                '"fake":true', '"fake": true') for a in ARMS):
            raise PermissionError("Hardware motion refused: the wrist read-back comes from the FAKE wrist publisher")
        base = HardwareRobot(cfg, list(ARMS), hardware=robot == "hardware", rehearsal=robot == "rehearsal",
                             confirmation=confirmation, wrist=wrist)
        for w in base.gate_warnings:
            log(f"  [rehearsal] on the real arms this would be REFUSED: {w}")
        held = {a: [float(v) for v in (cfg.arms[a].get("held_wrist_deg") or (0.0, 0.0, 0.0))] for a in ARMS}
        base.wrist_sent = []                      # (monotonic time, arm, [roll, pitch, yaw] deg) per joint target
        for a in plan.get("roll_arms") or []:     # (coop.edge_roll) the knife's roll turns in the run: its wrist is
            base.per_pose[a] = True               # commanded per joint target (Arm.wrist has the roll)
        st0 = base.state()
        for a in ARMS:                  # (2026-12-30, wax_layers' knife: the blade's angles at these joints)
            if base.per_pose[a]:
                held[a] = [float(v) for v in np.degrees(base.arms[a].wrist(np.asarray(st0[a][1], float)))]
        if robot == "hardware" or any(any(v) for v in held.values()) or any(f"{a}_jaw" in plan for a in ARMS) or \
                any(base.per_pose.values()):
            # Every real run commands the instruments (straight for T1 / T1.2 / T2 / T4): with the fork's nodes in
            # wrist_mode full they publish the wrist read-back only while something commands them (2026-11-19)
            # T8: hold the instrument wrists bent for the whole task BEFORE moving (the model, the controllers and the
            # plan assume it); verified on the read-back
            st = base.state()
            # 2026-12-12: before the wrists turn, check the turn itself with the arms where they stand (the blade must
            # not swing into the pole / camera / other instrument). Rehearsal: the fake wrist is already at the held
            # pose, so the turn is checked from a straight wrist (as nova2 leaves it)
            th_to = {a: np.radians(held[a]) for a in ARMS}
            th_from = {a: (np.asarray(st[a][3], float) if robot == "hardware" else np.zeros(3)) for a in ARMS}
            low = {a: float(st[a][0][2] - arm_offset(cfg, a)[2]) for a in ARMS}
            # (2026-12-31: after rope_cut the knife stood in the silicone at z 76 with its wrist already straight, and
            # this refused even the move home) only a wrist that has to TURN moves its tip up: the height rule is for those
            turning = [a for a in ARMS if np.degrees(np.max(np.abs(th_to[a] - th_from[a]))) > WRIST_TURN_TOL_DEG]
            if any(low[a] < WRIST_CLEAR_Z for a in turning):
                raise RuntimeError(f"the tips are too low to bend the wrists (z {low} mm < {WRIST_CLEAR_Z:g}: the tip moves up "
                                   "to ~35 mm): move the arms up first (nova2 Go to start)")
            why = hardware.wrist_turn_problem(cfg, {a: np.asarray(st[a][1], float) for a in ARMS}, th_from, th_to)
            if why:
                raise RuntimeError(why)
            if robot == "hardware":
                from .instrument_cmd import verify_held
                for a in ARMS:
                    cmd.set(a, held[a], 0.0)
                log(f"  instruments: wrists to {held} deg (15 deg/s, the arms do not move) ...")
                cmd.wait_reached(60.0)
                err = verify_held(wrist, held)
                log("  instruments: wrists at the held pose (read-back error " + ", ".join(f"{a} {e:.1f}" for a, e in err.items()) + " deg)")
                if any(base.per_pose.values()) or any((t or {}).get("turn") for t in (cfg.get("tasks") or {}).values()):
                    # (2026-12-30) the blade held under rcm: its wrist follows every joint target sent (the move to
                    # the start, the task), so the blade keeps its world orientation (the plan's, the controllers')
                    def _follow(arm, q, arms=base.arms):
                        w = [float(v) for v in np.degrees(arms[arm].wrist(np.asarray(q, float)))]
                        cmd.set(arm, wrist_deg=w)
                        base.wrist_sent.append((time.monotonic(), arm, w))
                    base.wrist_follow = _follow
                    log("  instruments: the " + ", ".join(a for a in ARMS if base.per_pose[a]) +
                        " wrist follows the arm's pose (blade held in the world, per joint target)")
            else:
                log("  [rehearsal] instruments: the fake wrist publishes the held pose; on the real arms the wrists would "
                    "be commanded there and verified first")
                if any(base.per_pose.values()):
                    # (2027-01-02) the wrist commands the real path would send per joint target (the knife's roll:
                    # coop.edge_roll), recorded and held to the instrument node's limits as InstrumentCommander.set
                    from .instrument_cmd import LIMITS

                    def _follow(arm, q, arms=base.arms):
                        w = [float(v) for v in np.degrees(arms[arm].wrist(np.asarray(q, float)))]
                        if any(abs(v) > lim for v, lim in zip(w, LIMITS)):
                            raise ValueError(f"{arm} wrist {w} beyond the node limits {LIMITS}")
                        base.wrist_sent.append((time.monotonic(), arm, w))
                    base.wrist_follow = _follow
                    log("  [rehearsal] instruments: the " + ", ".join(a for a in ARMS if base.per_pose[a]) +
                        " wrist commands per joint target are recorded (wrist_commands.txt), not sent")
        replay_ticks = cfg.get("replay_ticks")
        if replay_ticks is not None:
            # scripts/go_home.py --reverse: first let go (the jaws open), then the run played backwards to its start
            opener = [a for a in (cfg.get("replay_open") or []) if a in ARMS]
            if opener and robot == "hardware" and cmd is not None:
                for a in opener:
                    cmd.set(a, jaw=100.0)
                log(f"  instruments: {', '.join(opener)} jaws open (letting go) ...")
                cmd.wait_reached(10.0)
            hardware.replay(cfg, base, replay_ticks, log=log)
        q0 = {a: np.asarray(plan[f"q_{a}"][0], float) for a in ARMS}
        off = hardware.distance_to(cfg, base, q0)
        if off > hardware.START_TOL_MM:
            if not goto:
                raise RuntimeError(f"the arms are not at the plan start (tip / shaft up to {off:.1f} mm away > "
                                   f"{hardware.START_TOL_MM:g}): rerun with --goto-start (a slow, model-checked move)")
            hardware.goto_start(cfg, base, q0, log=log, lift_mm=float(cfg.get("goto_lift_mm") or 0.0))
    except BaseException:                                  # incl. Ctrl+C: stop the arms, release everything
        if base is not None:
            base.stop()
        if cmd is not None:
            cmd.close()
        wrist.close()
        if fake:
            fake.__exit__(None, None, None)
        raise
    return base, fake, wrist, cmd


def live_enable(ip):
    """Rehearsal / test harness ONLY (fake controllers): what the operator does in nova2 on the lab arms."""
    import socket as _s
    with _s.create_connection((ip, 29999), timeout=1.0) as c:
        c.sendall(b"EnableRobot()")
        c.recv(1024)
    time.sleep(0.05)


def evaluate(cfg, plan, result, task_name="swap"):
    """Clearances over time, task time, monitor / supervisor events."""
    task = cfg.tasks[task_name]
    rows = {a: [r for r in result.log if r["arm"] == a] for a in ARMS}
    n = min(len(v) for v in rows.values())
    rows = {a: v[:n] for a, v in rows.items()}
    t = np.array([r["t"] for r in rows["right"]])
    arms = {a: Arm(cfg, a) for a in ARMS}
    truth = getattr(result, "truth", None)
    if truth and len(truth) >= n:       # fault runs: judge the arms' TRUE state, not what a faulted feedback showed
        tips = {a: np.array([truth[k][a][0] for k in range(n)]) - arm_offset(cfg, a) for a in ARMS}
        q = {a: np.array([truth[k][a][1] for k in range(n)], float) for a in ARMS}
        theta = {a: np.array([truth[k][a][3] for k in range(n)], float) for a in ARMS}
    else:
        tips = {a: np.array([r["p"] for r in rows[a]]) - arm_offset(cfg, a) for a in ARMS}
        q = {a: np.array([r["q"] for r in rows[a]]) for a in ARMS}
        theta = {a: np.array([r["theta"] for r in rows[a]]) for a in ARMS}
    base = {a: base_pose(cfg, a)[:3, 3] for a in ARMS}
    keep_names = [b.name for b in geometry.build_world(cfg).keepouts]
    series = {"t": t, "tip_tip": [], "shaft_shaft": [], "shaft_pole": [], "shaft_camera": [],
              "keepout": {a: {k: [] for k in keep_names} for a in ARMS}}
    dist = getattr(result, "disturbance", None)          # T4: the setup is at its moved place from the resume on
    t_moved = dist.t_resume if dist is not None else None
    cfg_at = (lambda k: dist.cfg if t_moved is not None and t[k] >= t_moved else cfg)
    from . import housing
    housing_min = (np.inf, "")
    for k in range(n):
        sh = {a: tuple(s + base[a] for s in arms[a].shaft(q[a][k], theta[a][k])) for a in ARMS}
        c = clearances(cfg_at(k), {a: tips[a][k] for a in ARMS}, sh, {a: housing.frame_R(arms[a], q[a][k]) for a in ARMS})
        series.setdefault("housing", []).append(min(c["housing"].values()))
        hk = min(c["housing"], key=c["housing"].get)
        if c["housing"][hk] <= housing_min[0]:
            housing_min = (c["housing"][hk], hk)
        series["tip_tip"].append(c["tip_tip"])
        series["shaft_shaft"].append(c["shaft_shaft"])
        series["shaft_pole"].append(min(c["shaft_pole"].values()))
        series["shaft_camera"].append(min(c["shaft_camera"].values()))
        if "shaft_obstacle" in c:                                        # T9: shaft to the pencil
            series.setdefault("shaft_obstacle", []).append(min(c["shaft_obstacle"].values()))
        for a in ARMS:
            for name, d in c["keepout"][a].items():
                series["keepout"][a][name].append(d)
    for key in ("tip_tip", "shaft_shaft", "shaft_pole", "shaft_camera", "shaft_obstacle", "housing"):
        if key in series:
            series[key] = np.array(series[key])
    from . import tools                                       # the two instruments' real shapes, surface to surface
    tool_gap = tools.gap_pairs(cfg, tips["right"], tips["left"])
    tr = getattr(result, "turn", None)
    if tr and tr.get("t0") is not None:     # (a mid-run wrist turn) the turned tool's shape from the turn on (during
        k0 = int(np.searchsorted(t, tr["t0"]))                   # it the nearer of the two)
        g2 = tools.gap_pairs(tr["cfg"], tips["right"][k0:], tips["left"][k0:])
        k1 = int(np.searchsorted(t, tr.get("t1", t[-1])))
        g2[:max(0, k1 - k0)] = np.minimum(g2[:max(0, k1 - k0)], tool_gap[k0:k1])
        tool_gap = np.concatenate([tool_gap[:k0], g2])
    series["tool_gap"] = tool_gap
    tools_th = tools.threshold(cfg)
    for a in ARMS:
        series["keepout"][a] = {k: np.array(v) for k, v in series["keepout"][a].items()}
    series["tips"] = tips
    # schedule deviation; task time = both tips within settle_mm of the plan's end points and staying there
    s_plan = np.asarray(getattr(result, "plan_s", t))[:n]                    # plan-clock time of each sample
    ref = {a: np.column_stack([np.interp(s_plan, result.t_plan, result.ref[a][:, i]) for i in range(3)]) for a in ARMS}
    dev = {a: float(np.max(np.linalg.norm(tips[a] - ref[a], axis=1))) for a in ARMS}
    # per-tick record (ticks.npz, tracking.png): measured tip, plan reference, requested u_N and sent u, mode
    series["ref"] = ref
    series["track"] = {a: {"err": np.linalg.norm(tips[a] - ref[a], axis=1),
                           "uN": np.array([r["uN"] for r in rows[a]], float),
                           "u": np.array([r["u"] for r in rows[a]], float),
                           "modified": np.array([bool(r["modified"]) for r in rows[a]]),
                           "mode": np.array([r["mode"] for r in rows[a]])} for a in ARMS}
    goal = {a: np.asarray((dist.cfg.tasks[task_name] if t_moved is not None else task)[f"goal_{a}"], float) for a in ARMS}
    err = {a: np.linalg.norm(tips[a] - goal[a], axis=1) for a in ARMS}
    end = {a: np.linalg.norm(tips[a] - result.ref[a][-1], axis=1) for a in ARMS}
    settle = settle_mm(cfg, task_name)
    inside = (end["right"] <= settle) & (end["left"] <= settle)
    done = next((t[k] for k in range(n) if inside[k:].all()), None)
    events = []
    for a, trs in result.transitions.items():
        for tt, frm, to, why in trs:
            events.append({"t": round(float(tt), 2), "arm": a, "event": f"{frm} -> {to}", "reason": why})
    failures = {}
    for a in ARMS:
        for r in rows[a]:
            for name in filter(None, r["failed"].split(",")):
                f = failures.setdefault(f"{a}: {name}", {"first_t": round(float(r["t"]), 2), "ticks": 0})
                f["ticks"] += 1
    decisions = [r for a in ARMS for r in rows[a] if r["decision"]]
    keep_min = {a: {k: float(v.min()) for k, v in series["keepout"][a].items()} for a in ARMS}
    summary = {
        "robot": {"fake": "fake Nova 2 controllers (dry run, real-time ServoJ stream)",
                  "sim": "simulated tip plants (dry run)",
                  "hardware": "THE REAL NOVA 2 ARMS (real-time ServoJ stream)",
                  "rehearsal": "rehearsal of the real-arm path on the fake Nova 2 controllers"}[result.robot],
        "task_time_s": None if done is None else round(float(done), 2),
        "plan_duration_s": round(float(plan["t"][-1]), 2),
        "time_scale": round(result.scale, 2),
        "executed_duration_s": round(float(t[-1]), 2),
        "final_error_to_plan_end_mm": {a: round(float(end[a][-1]), 1) for a in ARMS},
        "final_error_to_task_goal_mm": {a: round(float(err[a][-1]), 1) for a in ARMS},
        "goal_tolerance_mm": task.goal_tolerance,
        "max_deviation_from_plan_mm": {a: round(dev[a], 1) for a in ARMS},
        "min_tip_tip_mm": round(float(series["tip_tip"].min()), 1),
        "tip_tip_threshold_mm": tools_th + 2.0 * float(cfg.instrument.shaft_radius),   # tips = the chains' ends
        "min_tool_gap_mm": round(float(tool_gap.min()), 1), "tool_gap_threshold_mm": tools_th,
        "min_shaft_shaft_mm": round(float(series["shaft_shaft"].min()), 1),
        "min_shaft_pole_mm": round(float(series["shaft_pole"].min()), 1),
        "min_shaft_camera_mm": round(float(series["shaft_camera"].min()), 1),
        "min_housing_mm": round(float(housing_min[0]), 1), "min_housing_pair": housing_min[1],
        **({"min_shaft_obstacle_mm": round(float(series["shaft_obstacle"].min()), 1)} if "shaft_obstacle" in series else {}),
        "shaft_threshold_mm": cfg.monitors.shaft_min_distance,
        "obstacle_threshold_mm": max(float(cfg.monitors.shaft_min_distance),            # 2026-12-20: any instrument
                                     float(cfg.monitors.get("obstacle_min_distance", 0.0))),   # part to an obstacle
        "min_keepout_margin_mm": {a: {k: round(v, 1) for k, v in keep_min[a].items()} for a in ARMS},
        "modes": sorted({r["mode"] for a in ARMS for r in rows[a]}),
        "supervisor_events": events,
        "monitor_failures": failures,
        "filter_modified_fraction": round(float(np.mean([r["modified"] for r in decisions])), 3) if decisions else 0.0,
        "servoj_commands_streamed": len(result.sent),
        "controller_replies": dict(getattr(result, "replies", {}) or {}),
        "controller_rejections": {a: len(v) for a, v in (getattr(result, "rejected", {}) or {}).items()},
        "late_ticks": result.late_ticks,
        "no_sponge_setup": bool(getattr(result, "no_sponge_setup", False)),
    }
    # (user 2026-12-31: the real tube_cut run self-collided) each arm's own parts, every 5th tick (selfcollision.py,
    # a lower bound of the real distance, capped at its CAP_MM) and the shoulder singularity distance
    from .selfcollision import CAP_MM, shared, shoulder_distance
    selfc = shared(cfg)
    summary["min_self_clearance_mm"], summary["min_shoulder_distance_mm"] = {}, {}
    for a in ARMS:
        vals = [selfc.clearance(a, q[a][k]) for k in range(0, n, 5)]
        k_min = int(np.argmin([v for v, _ in vals]))
        summary["min_self_clearance_mm"][a] = {"mm": round(float(vals[k_min][0]), 1), "parts": vals[k_min][1],
                                               "t": round(float(t[5 * k_min]), 2), "cap_mm": CAP_MM}
        summary["min_shoulder_distance_mm"][a] = round(float(min(shoulder_distance(qq) for qq in q[a][::5])), 1)
    summary["self_clearance_threshold_mm"] = float((cfg.get("joint_limits") or {}).get("self_clearance_mm", 0.0))
    if any(arms[a].pivot is not None for a in ARMS):        # rcm: the shaft's sideways offset at the pivot, from the joints
        lat = {a: np.array([np.linalg.norm(arms[a].pivot.lateral(qq)) for qq in q[a]]) for a in ARMS}
        series["rcm_lateral"] = lat
        summary["rcm"] = {"max_lateral_mm": {a: round(float(lat[a].max()), 3) for a in ARMS},
                          "limit_mm": float(cfg.rcm.lateral_max) - float(cfg.rcm.get("allowance", 0.0)),
                          "pivot_world_mm": {a: list(cfg.rcm.arms[a].port) for a in ARMS}}
    if getattr(result, "stuck_at", None) is not None:
        summary["stuck"] = {"t": round(float(result.stuck_at), 2), "ended": "both arms retracted and held; task ended"}
    if dist is not None:
        summary["disturbance"] = {"shift_xy_mm": dist.shift_xy, "keyboard": dist.keyboard,
                                  "events": [{"t": round(float(tt), 2), "event": e, "plan_clock_s": round(float(ps), 2)}
                                             for tt, e, ps in dist.events],
                                  "hold_s": (round(float(dist.t_resume - dist.t_hold), 2) if dist.t_resume else None)}
    jaw = {a: np.interp(s_plan, *jt) for a, jt in getattr(result, "jaw", {}).items()}    # planned jaw opening (%) per sample
    return summary, series, {"tips": tips, "q": q, "theta": theta, "ref": ref, "jaw": jaw,
                             "mode": {a: [r["mode"] for r in rows[a]] for a in ARMS}}

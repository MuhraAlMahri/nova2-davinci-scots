"""
T4, keypress version (user 2026-11-16): the sponge platform moves during the swap; the arms stop, switch to safety
controllers for the moved scene, re-plan the rest and finish the swap at the moved goals.

The camera is not connected to this code, so a person signals the move (two Enter presses) and the move is a
KNOWN shift (tasks.t4.disturbance.shift_xy, e.g. 8 mm to a tape mark):

    1. Enter        -> HOLD: the plan clock stops, both arms hold their current plan point (the safety filter and
                       every monitor keep running).
    2. the person slides the platform (sponge, plate, load cells) by shift_xy, hand back out of the workspace.
    3. Enter again  -> RESUME: both arms switch to the safety controllers synthesized for the moved scene, and the
                       plan continues as "the rest of the swap, then both tips move with the sponge by shift_xy".

Everything for the moved scene is prepared BEFORE streaming (nothing is computed in the 50 Hz loop):
moved_cfg() shifts the setup, the controllers are synthesized for it (cached per config), and moved_plan() checks the
WHOLE swap plus the shift tail against the moved scene with plan.check. Every suffix of a checked plan is checked too
(each 0.1 s sub-step is checked on its own, both arms on the same clock), so resuming from wherever the arms stopped
is covered. If the moved plan fails its checks, nothing is streamed.

In the simulation, on the fake controllers and in the rehearsal, a simulated operator presses Enter when the plan
clock reaches sim_hold_at x the plan, and again sim_hold_s later.
"""

import copy
import queue
import sys
import threading

import numpy as np

from .plan import ARMS, check


def moved_cfg(cfg, task_name, shift_xy):
    """The config with the sponge platform (sponge, frame plate, load cells) and the task goals moved by shift_xy."""
    c = copy.deepcopy(cfg)
    d = np.array([float(shift_xy[0]), float(shift_xy[1])])
    t = c.task
    t.sponge.center_xy = [round(float(v), 3) for v in np.asarray(t.sponge.center_xy, float) + d]
    t.frame.origin_xy = [round(float(v), 3) for v in np.asarray(t.frame.origin_xy, float) + d]
    task = c.tasks[task_name]
    for a in ARMS:
        g = np.asarray(task[f"goal_{a}"], float)
        task[f"goal_{a}"] = [float(g[0] + d[0]), float(g[1] + d[1]), float(g[2])]
    c.disturbance_active = {"shift_xy": [float(v) for v in d]}
    return c


def shift_tail(shift_xy, dt=0.1, step=1.0):
    """Whole-mm steps (step mm per dt per axis: an input-grid velocity) that add up to shift_xy, both axes together."""
    d = np.array([float(shift_xy[0]), float(shift_xy[1]), 0.0])
    n = int(np.ceil(np.max(np.abs(d)) / step - 1e-9))
    out, pos = [], np.zeros(3)
    for _ in range(n):
        s = np.clip(d - pos, -step, step)
        pos = pos + s
        out.append(pos.copy())
    if not np.allclose(pos, d):
        raise ValueError(f"shift_xy {shift_xy} must be whole mm")
    return np.array(out).reshape(-1, 3)


def moved_plan(cfg_m, plan, controllers_m, shift_xy):
    """The plan's nodes, then both tips follow the sponge by shift_xy; checked against the moved scene."""
    dt = float(np.round(plan["right_node_t"][1] - plan["right_node_t"][0], 6))     # the plan's node step (0.1 s)
    tail = shift_tail(shift_xy, dt)
    paths = {}
    for a in ARMS:
        p = np.asarray(plan[f"{a}_nodes"], float)[:, :3]
        p = np.vstack([p, p[-1] + tail])
        t = np.arange(len(p)) * dt
        paths[a] = {"p": p, "t": t, "u": np.round(np.diff(p, axis=0) / np.diff(t)[:, None], 6)}
    checks, t, ref, joints = check(cfg_m, paths, controllers_m)
    if not checks["ok"]:
        raise RuntimeError(f"the plan for the moved sponge fails its checks: {checks}")
    return {"t": t, "right": ref["right"], "left": ref["left"], "q_right": joints["right"], "q_left": joints["left"],
            "right_nodes": paths["right"]["p"], "left_nodes": paths["left"]["p"],
            "right_node_t": paths["right"]["t"], "left_node_t": paths["left"]["t"],
            "report": dict(plan["report"], checks=checks, disturbance={"shift_xy": list(map(float, shift_xy)),
                                                                       "tail_s": round(len(tail) * dt, 2)}),
            "source": f"{plan['source']}, then the sponge shift {list(shift_xy)} mm, checked on the moved scene"}


class Disturbance:
    """What execute() needs: the moved scene (cfg, controllers, plan) and the operator's two presses."""

    def __init__(self, cfg_m, controllers_m, plan_m, spec, keyboard):
        self.cfg, self.controllers, self.plan = cfg_m, controllers_m, plan_m
        self.shift_xy = list(map(float, spec.shift_xy))
        self.hold_at = float(spec.get("sim_hold_at", 0.4))
        self.hold_s = float(spec.get("sim_hold_s", 4.0))
        self.hold_max_s = float(spec.get("hold_max_s", 120.0))
        self.keyboard = keyboard
        self.presses = queue.Queue()
        self.events = []                  # (run time s, "hold" | "resume" | "timeout", plan-clock s)
        self._held_at = None
        self._reader = None               # started at the first poll (after the typed confirmation was read)

    def _read_keys(self):
        try:                                # an Enter typed before the swap started (e.g. during the goto) is dropped
            import termios
            if sys.stdin.isatty():
                termios.tcflush(sys.stdin, termios.TCIFLUSH)
        except (ImportError, OSError):
            pass
        for _ in sys.stdin:
            self.presses.put(True)

    def _pressed(self):
        try:
            self.presses.get_nowait()
            return True
        except queue.Empty:
            return False

    def poll(self, now, plan_s, plan_end):
        """'hold', 'resume', 'timeout' or None for this tick."""
        if self.keyboard and self._reader is None:
            self._reader = threading.Thread(target=self._read_keys, daemon=True)
            self._reader.start()
        state = self.state
        if state == "run":
            hit = self._pressed() if self.keyboard else plan_s >= self.hold_at * plan_end
            if hit:
                self._held_at = now
                self.events.append((now, "hold", plan_s))
                return "hold"
        elif state == "hold":
            hit = self._pressed() if self.keyboard else now - self._held_at >= self.hold_s
            if hit:
                self.events.append((now, "resume", plan_s))
                return "resume"
            if now - self._held_at > self.hold_max_s:
                self.events.append((now, "timeout", plan_s))
                return "timeout"
        return None

    @property
    def state(self):
        if not self.events:
            return "run"
        return {"hold": "hold", "resume": "resumed", "timeout": "timeout"}[self.events[-1][1]]

    @property
    def t_hold(self):
        return next((t for t, e, _ in self.events if e == "hold"), None)

    @property
    def t_resume(self):
        return next((t for t, e, _ in self.events if e == "resume"), None)

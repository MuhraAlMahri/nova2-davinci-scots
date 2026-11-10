"""
Offline simulation: a tip plant and a synthetic operator.

    plant = TipPlant(p0, w_max=8, tau=0.0, b=None)   # p_dot = u + w; optional delay and decel limit
    op = WaypointOperator(waypoints, speed=30)        # steers toward targets like a human would

Copied from rob8501_safe_teleop/safe_teleop/sim.py (this group, 2026-11) unchanged.
"""

from collections import deque

import numpy as np


class TipPlant:
    """Tip position under velocity commands, integrated at dt_sim.

    tau: command-to-motion delay (s); b: deceleration/acceleration limit (mm/s^2, None = instant);
    w_max: bounded disturbance per axis (uniform, redrawn every `w_hold` s).
    With a reference p_ref (position-controlled robot) the tip also tracks the delayed reference with
    gain kp (1/s), so the tracking error stays bounded instead of drifting."""

    def __init__(self, p0, w_max=0.0, tau=0.0, b=None, dt_sim=0.002, w_hold=0.1, seed=0, kp=4.0):
        self.p = np.array(p0, float)
        self.v = np.zeros(3)
        self.w_max, self.tau, self.b, self.dt = w_max, tau, b, dt_sim
        self.kp = kp
        self.queue = deque([(np.zeros(3), None)] * max(0, int(round(tau / dt_sim))))
        self.rng = np.random.default_rng(seed)
        self.w_hold, self.w_t, self.w = w_hold, 0.0, np.zeros(3)
        self.push = np.zeros(3)      # external velocity acting directly on the tip (slip, push), mm/s

    def step(self, u_cmd, duration, p_ref=None):
        """Apply u_cmd (mm/s) for `duration` s (tracking p_ref if given). Returns the new tip position."""
        for _ in range(int(round(duration / self.dt))):
            self.queue.append((np.asarray(u_cmd, float), None if p_ref is None else np.asarray(p_ref, float)))
            u, ref = self.queue.popleft()
            commanded = np.linalg.norm(u) > 1e-9          # executing a motion command (not just holding)
            if ref is not None:
                u = u + self.kp * (ref - self.p)
            if self.b is None:
                self.v = u.copy()
            else:
                dv = u - self.v
                n = np.linalg.norm(dv)
                limit = self.b * self.dt
                self.v = u.copy() if n <= limit else self.v + dv * (limit / n)
            self.w_t -= self.dt
            if self.w_t <= 0.0:
                self.w = self.rng.uniform(-self.w_max, self.w_max, 3)
                self.w_t = self.w_hold
            # The tracking error w comes from executing motion; a position-controlled arm that holds
            # (zero command) does not wander (assumption ledger; the residual monitor checks it live).
            moving = commanded if ref is not None else np.linalg.norm(self.v) > 1e-9
            self.p = self.p + self.dt * (self.v + (self.w if moving else 0.0) + self.push)
        return self.p.copy()


class WaypointOperator:
    """Operator intent: drive the tip toward each waypoint at up to `speed` (mm/s), dwell, go on."""

    def __init__(self, waypoints, speed=30.0, gain=2.0, tol=2.0, dwell=0.5, timeout=20.0):
        self.waypoints = [np.asarray(w, float) for w in waypoints]
        self.speed, self.gain, self.tol, self.dwell, self.timeout = speed, gain, tol, dwell, timeout
        self.index, self.t_reached, self.t_started = 0, None, 0.0
        self.reached = []          # (waypoint index, time reached or None if timed out)

    @property
    def done(self):
        return self.index >= len(self.waypoints)

    def command(self, p, t):
        if self.done:
            return np.zeros(3)
        goal = self.waypoints[self.index]
        error = goal - p
        if np.linalg.norm(error) < self.tol and self.t_reached is None:
            self.t_reached = t
        if self.t_reached is not None and t - self.t_reached >= self.dwell:
            self.reached.append((self.index, self.t_reached))
            self.index, self.t_reached, self.t_started = self.index + 1, None, t
            return self.command(p, t)
        if t - self.t_started > self.timeout:           # the operator gives up on this target
            self.reached.append((self.index, None))
            self.index, self.t_reached, self.t_started = self.index + 1, None, t
            return self.command(p, t)
        u = self.gain * error
        n = np.max(np.abs(u))
        return u * (self.speed / n) if n > self.speed else u

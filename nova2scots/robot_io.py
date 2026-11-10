"""
Robot side: the same interface for simulation, dry run and (guarded) hardware.

    robot.state()            -> {arm: (tip position in the arm base frame, joints deg, stamp, wrist rad)}
    robot.command(arm, u, dt) apply tip velocity u (mm/s) for dt s; u = None means hold
    robot.stop()

SimRobot       tip plants with delay tau and deceleration b (the model the lab measures)
DryRunRobot    SimRobot + the ServoJ strings that WOULD be sent, logged, never sent
HardwareRobot  real arms. Refuses unless constructed with hardware=True AND the operator typed
               CONFIRM_PHRASE; tip speed is capped at safety.hardware_speed_cap regardless of
               the filter; ResetRobot on stop. Not used in the offline build.

Copied from rob8501_safe_teleop/safe_teleop/robot_io.py (this group, 2026-11); adapted: state() also returns the measured wrist angles (straight in simulation; the instrument_state.py read-back comes with the live I/O block), the fake controllers are enabled before streaming, and hardware is refused unless both TCPs are verified (arms.<arm>.tcp_status).
"""

import socket
import struct
import threading
import time

import numpy as np

from .arm import Arm
from .sim import TipPlant

CONFIRM_PHRASE = "I AM AT THE E-STOP AND THE WORKSPACE IS CLEAR"


def lead_limit(cfg):
    """Anti-windup: the streamed reference may lead the measured tip by at most this (mm)."""
    return cfg.grid.u_max * cfg.timing.tau + cfg.monitors.residual_max


def clamp_reference(p_ref, p_meas, limit):
    gap = p_ref - p_meas
    n = np.linalg.norm(gap)
    return p_ref if n <= limit else p_meas + gap * (limit / n)


class SimRobot:
    def __init__(self, cfg, start_tips, tau=None, b=None, w_max=None, seed=0):
        self.cfg = cfg
        tau = cfg.timing.tau if tau is None else tau
        b = cfg.model.b_decel if b is None else b
        w_max = cfg.model.w_max if w_max is None else w_max
        self.arms = {a: Arm(cfg, a) for a in start_tips}
        self.theta = {a: np.zeros(3) for a in start_tips}             # measured wrist angles (simulated: straight)
        self.plants = {a: TipPlant(p, w_max=w_max, tau=tau, b=b, seed=seed + i) for i, (a, p) in enumerate(start_tips.items())}
        self.q = {a: self.arms[a].ik(p, self.arms[a].q_start) for a, p in start_tips.items()}
        self.t = 0.0
        self.extra_disturbance = {a: np.zeros(3) for a in start_tips}   # fault injection: external push (mm/s)
        self.p_ref = {a: np.array(p, float) for a, p in start_tips.items()}   # what a position-controlled arm tracks
        self.lead = lead_limit(cfg)

    def state(self):
        out = {}
        for a, plant in self.plants.items():
            q = self.arms[a].ik(plant.p, self.q[a])
            self.q[a] = q if q is not None else self.q[a]
            out[a] = (plant.p.copy(), self.q[a], self.t, self.theta[a].copy())
        return out

    def command(self, arm, u, dt):
        u = np.zeros(3) if u is None else np.asarray(u, float)
        plant = self.plants[arm]
        self.p_ref[arm] = clamp_reference(self.p_ref[arm] + u * dt, plant.p, self.lead)
        plant.push = self.extra_disturbance[arm]
        plant.step(u, dt, p_ref=self.p_ref[arm])

    def advance(self, dt):
        self.t += dt

    def now(self):
        """The clock of the state stamps (feedback-age monitor)."""
        return self.t

    def stop(self):
        pass


class DryRunRobot(SimRobot):
    """Simulated motion plus a log of the exact ServoJ commands a hardware run would stream."""

    def __init__(self, cfg, start_tips, **kw):
        super().__init__(cfg, start_tips, **kw)
        self.q_ref = dict(self.q)
        self.sent = []            # (t, arm, command string)

    def command(self, arm, u, dt):
        super().command(arm, u, dt)                          # updates the (clamped) reference
        if u is None:
            return                                           # hold: nothing is streamed
        q = self.arms[arm].ik(self.p_ref[arm], self.q_ref[arm])
        if q is None:
            raise RuntimeError(f"{arm}: no IK for the reference tip {self.p_ref[arm].round(1)}")
        self.q_ref[arm] = q
        self.sent.append((self.t, arm, "ServoJ(" + ",".join(f"{v:.4f}" for v in q) + ",t=0.02)"))


class HardwareRobot:
    """Streams ServoJ to the Nova 2 arms. Guarded: see module docstring. Never used offline."""

    PACKET = 1440

    FAKE_IPS = {"right": "127.0.0.2", "left": "127.0.0.3"}    # nova2_slave_control fake_robot

    def __init__(self, cfg, arms, hardware=False, confirmation="", fake=False):
        if not fake:
            if not hardware:
                raise PermissionError("HardwareRobot needs --hardware (hardware=True). Default is dry run.")
            if confirmation.strip() != CONFIRM_PHRASE:
                raise PermissionError(f"Hardware motion refused: type exactly '{CONFIRM_PHRASE}'.")
            for a in arms:
                if cfg.arms[a].tcp_status != "verified":
                    raise PermissionError(f"{a.capitalize()} arm refused: its TCP is not verified on the robot "
                                          f"(arms.{a}.tcp_status = {cfg.arms[a].tcp_status}).")
            raise PermissionError("Real hardware is not wired up in this project yet (live I/O block).")
        self.cfg, self.cap = cfg, float(cfg.safety.hardware_speed_cap)
        self.lead = lead_limit(cfg)
        self.arms = {a: Arm(cfg, a) for a in arms}
        self.ip = {a: (self.FAKE_IPS[a] if fake else cfg.arms[a].ip) for a in arms}
        self.theta = {a: np.zeros(3) for a in arms}      # wrist read-back (instrument_state.py) in the live I/O block
        self.q = {a: None for a in arms}
        self.stamp = {a: None for a in arms}
        self.stop_event = threading.Event()
        for a in arms:
            threading.Thread(target=self._feedback, args=(a,), daemon=True).start()
        deadline = time.monotonic() + 3.0
        while any(v is None for v in self.q.values()):
            if time.monotonic() > deadline:
                raise RuntimeError("no state on port 30004")
            time.sleep(0.01)
        for a in arms:
            if fake:                                          # the fake controllers start disabled (mode 4)
                self._dashboard(a, "EnableRobot()")
                time.sleep(0.05)
            mode = self._dashboard(a, "RobotMode()")
            if "{5}" not in mode.replace(" ", ""):
                raise RuntimeError(f"{a} arm must be enabled and idle (mode 5): {mode}")
        self.motion = {a: socket.create_connection((self.ip[a], 30003), timeout=3.0) for a in arms}
        # The controller answers EVERY motion command ("code,{},<command>;"). The replies must be read: unread, they
        # fill our receive buffer, the controller's reply send stalls and it drops the connection (seen on the fake
        # controller: connection reset after ~25 s of streaming). Non-zero codes are rejections.
        self.replies = {a: 0 for a in arms}
        self.rejected = {a: [] for a in arms}
        self.motion_lost = {a: False for a in arms}
        for a in arms:
            threading.Thread(target=self._drain, args=(a,), daemon=True).start()
        self.p_ref = {a: self.arms[a].tip(np.array(self.q[a])) for a in arms}
        self.sent = []                                    # (monotonic time, arm, command) for the dry-run log
        self.q_ref = {a: np.array(self.q[a]) for a in arms}
        for a in arms:
            self._dashboard(a, "SpeedFactor(100)")      # ServoJ timing must not be scaled

    def _dashboard(self, arm, command):
        with socket.create_connection((self.ip[arm], 29999), timeout=3.0) as s:
            s.sendall(command.encode())
            return s.recv(4096).decode(errors="ignore")

    def _feedback(self, arm):
        deadline = time.monotonic() + 3.0
        while True:                                       # the controller may still be starting: retry until the deadline
            try:
                s = socket.create_connection((self.ip[arm], 30004), timeout=3.0)
                break
            except OSError:
                if time.monotonic() > deadline or self.stop_event.is_set():
                    return
                time.sleep(0.05)
        with s:
            buf = b""
            while not self.stop_event.is_set():
                buf += s.recv(self.PACKET * 4)
                while len(buf) >= self.PACKET:
                    pkt, buf = buf[:self.PACKET], buf[self.PACKET:]
                    self.q[arm] = list(struct.unpack_from("<6d", pkt, 432))
                    self.stamp[arm] = time.monotonic()
                    if struct.unpack_from("<b", pkt, 1029)[0]:
                        self.stop()

    def _drain(self, arm):
        sock, buf = self.motion[arm], b""
        sock.settimeout(0.5)
        while not self.stop_event.is_set():
            try:
                data = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            buf += data
            while b";" in buf:
                reply, buf = buf.split(b";", 1)
                self.replies[arm] += 1
                text = reply.decode(errors="ignore").strip()
                if not text.startswith("0,"):
                    self.rejected[arm].append(text[:120])
        if not self.stop_event.is_set():
            self.motion_lost[arm] = True

    def state(self):
        return {a: (self.arms[a].tip(np.array(self.q[a]), self.theta[a]), np.array(self.q[a]), self.stamp[a],
                    self.theta[a].copy()) for a in self.arms}

    def command(self, arm, u, dt):
        if self.motion_lost[arm]:
            raise ConnectionError(f"{arm}: the controller closed the motion connection")
        if u is None:
            return
        u = np.asarray(u, float)
        n = np.max(np.abs(u))
        if n > self.cap:
            u = u * (self.cap / n)                      # independent cap, whatever the filter sent
        p_meas = self.arms[arm].tip(np.array(self.q[arm]))
        self.p_ref[arm] = clamp_reference(self.p_ref[arm] + u * dt, p_meas, self.lead)
        q = self.arms[arm].ik(self.p_ref[arm], self.q_ref[arm])
        if q is None:
            self.stop()
            raise RuntimeError(f"{arm}: no IK for the reference tip")
        self.q_ref[arm] = q
        command = "ServoJ(" + ",".join(f"{v:.4f}" for v in q) + ",t=0.02)"
        self.motion[arm].sendall(command.encode())
        self.sent.append((time.monotonic(), arm, command))

    def advance(self, dt):
        pass

    def now(self):
        return time.monotonic()

    def stop(self):
        for a in self.arms:
            try:
                self._dashboard(a, "ResetRobot()")
            except OSError:
                pass
        self.stop_event.set()

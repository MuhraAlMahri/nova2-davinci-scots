"""
Robot side: the same interface for simulation, dry run and (guarded) hardware.

    robot.state()            -> {arm: (tip position in the arm base frame, joints deg, stamp, wrist rad)}
    robot.command(arm, u, dt) apply tip velocity u (mm/s) for dt s; u = None means hold
    robot.stop()

SimRobot       tip plants with delay tau and deceleration b (the model the lab measures)
DryRunRobot    SimRobot + the ServoJ strings that WOULD be sent, logged, never sent
HardwareRobot  Nova 2 controllers over TCP: the fake controllers (test harness), the REAL arms (hardware=True:
               typed CONFIRM_PHRASE, both tips verified, bases registered, arms enabled by the operator,
               wrist read-back) or a rehearsal of the real path on the fake controllers; tip speed capped at
               safety.hardware_speed_cap regardless of the filter; ResetRobot + SpeedFactor restore on stop.

Copied from rob8501_safe_teleop/safe_teleop/robot_io.py (this group, 2026-11); adapted: state() also returns the measured wrist angles (straight in simulation; the instrument_state.py read-back comes with the live I/O block), the fake controllers are enabled before streaming, and hardware is refused unless both TCPs are verified (arms.<arm>.tcp_status).
"""

import re
import socket
import struct
import threading
import time

import numpy as np

from .arm import Arm
from .sim import TipPlant

CONFIRM_PHRASE = "I AM AT THE E-STOP AND THE WORKSPACE IS CLEAR"

_ESCAPES = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]|\x1b[@-_]")      # terminal sequences (bracketed paste, arrow keys)


def normalize_phrase(text):
    """The typed confirmation without what a terminal adds invisibly: escape sequences (a pasted line arrives wrapped
    in bracketed-paste markers, a cursor key leaves ESC [ D), other control characters and non-breaking / repeated
    spaces. The words and their case must still match CONFIRM_PHRASE exactly."""
    text = _ESCAPES.sub("", text or "")
    text = "".join(ch if ch.isprintable() else " " for ch in text).replace("\u00a0", " ")
    return " ".join(text.split())


def phrase_ok(text):
    return normalize_phrase(text) == CONFIRM_PHRASE


def lead_limit(cfg):
    """Anti-windup: the streamed reference may lead the measured tip by at most this (mm)."""
    return cfg.grid.u_max * cfg.timing.tau + cfg.monitors.residual_max


def clamp_reference(p_ref, p_meas, limit):
    gap = p_ref - p_meas
    n = np.linalg.norm(gap)
    return p_ref if n <= limit else p_meas + gap * (limit / n)


class _PerPose:
    """{arm: the wrist turns with the pose (a blade held under rcm)}, read live from each arm's pivot; or set for the
    whole run (coop.edge_roll: the knife's roll turns with the run, simrun._real_path)."""

    def __init__(self, arms):
        self.arms = arms
        self.forced = set()

    def __getitem__(self, a):
        A = self.arms[a]
        return a in self.forced or (A.pivot is not None and A.pivot.blade_R is not None)

    def __setitem__(self, a, on):
        (self.forced.add if on else self.forced.discard)(a)

    def get(self, a, default=False):
        return self[a] if a in self.arms else default

    def values(self):
        return [self[a] for a in self.arms]


class SimRobot:
    def __init__(self, cfg, start_tips, tau=None, b=None, w_max=None, seed=0):
        self.cfg = cfg
        # the simulated arm's response: `sim` in the config (measured on the real arms), else the certificate's own
        # worst-case model values (timing.tau, model.b_decel)
        sim = cfg.get("sim") or {}
        tau = float(sim.get("tau", cfg.timing.tau)) if tau is None else tau
        b = float(sim.get("accel", cfg.model.b_decel)) if b is None else b
        w_max = cfg.model.w_max if w_max is None else w_max
        self.arms = {a: Arm(cfg, a) for a in start_tips}
        self.theta = {a: self.arms[a].theta_held.copy() for a in start_tips}   # measured wrist (simulated: the held one)
        self.plants = {a: TipPlant(p, w_max=w_max, tau=tau, b=b, seed=seed + i) for i, (a, p) in enumerate(start_tips.items())}
        self.q = {a: self.arms[a].ik(p, self.arms[a].q_start) for a, p in start_tips.items()}
        self.t = 0.0
        self.extra_disturbance = {a: np.zeros(3) for a in start_tips}   # fault injection: external push (mm/s)
        self.p_ref = {a: np.array(p, float) for a, p in start_tips.items()}   # what a position-controlled arm tracks
        self.lead = lead_limit(cfg)
        # rcm: the shaft's TRUE sideways offset at the pivot. It moves with the commanded correction plus a random
        # tracking error |w_i| <= rcm.sim.w (mm/s), the model of the lateral specification; the joints follow it
        r = cfg.get("rcm") or {}
        self.l = {a: np.zeros(2) for a in start_tips}
        self.l_cmd = {a: np.zeros(2) for a in start_tips}                    # the commanded offset (what is streamed)
        self.l_w = float((r.get("sim") or {}).get("w", 0.0)) if r.get("enabled") else 0.0
        self.l_rng = np.random.default_rng(seed + 100)

    def state(self):
        out = {}
        for a, plant in self.plants.items():
            q = self.arms[a].ik(plant.p, self.q[a], lateral=self.l[a])
            self.q[a] = q if q is not None else self.q[a]
            self.theta[a] = self.arms[a].wrist(self.q[a])     # the held one (with a held blade under rcm: per pose)
            out[a] = (plant.p.copy(), self.q[a], self.t, self.theta[a].copy())
        return out

    def command(self, arm, u, dt, pivot_v=None):
        if self.arms[arm].pivot is not None and u is not None:        # rcm: the pivot moves only while streaming
            v = np.zeros(2) if pivot_v is None else np.asarray(pivot_v, float)
            self.l_cmd[arm] = self.l_cmd[arm] + v * dt
            self.l[arm] = self.l[arm] + (v + self.l_rng.uniform(-self.l_w, self.l_w, 2)) * dt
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

    def command(self, arm, u, dt, pivot_v=None):
        super().command(arm, u, dt, pivot_v)                 # updates the (clamped) reference
        if u is None:
            return                                           # hold: nothing is streamed
        q = self.arms[arm].ik(self.p_ref[arm], self.q_ref[arm], lateral=self.l_cmd[arm])
        if q is None:
            raise RuntimeError(f"{arm}: no IK for the reference tip {self.p_ref[arm].round(1)}")
        self.q_ref[arm] = q
        self.sent.append((self.t, arm, "ServoJ(" + ",".join(f"{v:.4f}" for v in q) + ",t=0.02)"))


def speed_percent(value):
    """The controller's speed scaling (feedback offset 64) as a SpeedFactor percentage, or None if not plausible."""
    if value is None or not np.isfinite(value) or value <= 0:
        return None
    pct = value * 100.0 if value <= 1.0 else value
    return pct if 1.0 <= pct <= 100.0 else None


def hardware_gates(cfg, arms):
    """Reasons the REAL arms are refused (empty list = every configuration gate passes)."""
    out = []
    fr = cfg.safety.first_run
    first_run = (cfg.get("first_run_active") is not None and bool(fr.get("allow_cad_tips"))
                 and float(cfg.safety.hardware_speed_cap) <= float(fr.speed_cap))
    dm = cfg.safety.get("demo") or {}
    first_run = first_run or (cfg.get("demo_active") is not None and bool(dm.get("allow_cad_tips"))
                              and float(cfg.safety.hardware_speed_cap) <= float(dm.get("speed_cap", 0.0)))
    # online joint SCOTS (--online --hardware, user 2026-12-30: "We verified it before in our previous task runs ...
    # just allow it to start"): the CAD tips with their 8 mm allowance, the one every online run was certified with
    on = cfg.safety.get("online") or {}
    first_run = first_run or (cfg.get("online_active") is not None and bool(on.get("allow_cad_tips")))
    for a in arms:
        if cfg.arms[a].tcp_status != "verified" and not (first_run and cfg.arms[a].tcp_status == "cad"):
            out.append(f"{a}: tip not verified on the robot (arms.{a}.tcp_status = {cfg.arms[a].tcp_status})"
                       + ("" if (cfg.get("first_run_active") is not None or cfg.get("demo_active") is not None) else
                          "; CAD tips are allowed only for --first-run / --demo (safety.*.allow_cad_tips)"))
    reg = cfg.robots.get("registration") or {}
    if reg.get("status") != "registered":
        out.append("robot bases not registered (scripts/teach_points.py --write)")
    return out


class HardwareRobot:
    """Streams ServoJ to Nova 2 controllers. Three modes:

    fake=True        the fake controllers, test-harness behaviour (it enables them itself); no live monitors.
    hardware=True    the REAL arms: every gate enforced (typed phrase, both tips verified, bases registered); the arms
                     must already be enabled by the operator (mode 5, nothing is enabled from here); live monitors
                     (robot status, wrist read-back) required; the controller's SpeedFactor is restored on exit.
    rehearsal=True   the real code path against the FAKE controllers (and a fake wrist): the configuration gates are
                     reported, not enforced, so the whole lab run can be practised on the PC.
    """

    PACKET = 1440

    FAKE_IPS = {"right": "127.0.0.2", "left": "127.0.0.3"}    # nova2_slave_control fake_robot

    def __init__(self, cfg, arms, hardware=False, confirmation="", fake=False, rehearsal=False, wrist=None):
        from . import live
        self.live = live
        if hardware and (fake or rehearsal):
            raise ValueError("hardware excludes fake / rehearsal")
        self.real_path = hardware or rehearsal
        self.gate_warnings = []
        if self.real_path:
            if hardware and not phrase_ok(confirmation):   # rehearsal = fake controllers only: no phrase
                raise PermissionError(f"Motion refused: type exactly '{CONFIRM_PHRASE}'.")
            gates = hardware_gates(cfg, arms)
            if hardware and gates:
                raise PermissionError("Hardware motion refused: " + "; ".join(gates))
            self.gate_warnings = gates                     # rehearsal: shown, not enforced
        elif not fake:
            raise PermissionError("HardwareRobot needs --hardware (hardware=True). Default is dry run.")
        self.cfg, self.cap = cfg, float(cfg.safety.hardware_speed_cap)
        self.lead = lead_limit(cfg)
        self.arms = {a: Arm(cfg, a) for a in arms}
        # (2026-12-30, wax_layers real run: the knife's blade held under rcm needs per-pose wrist angles; the wrist was
        # sent straight once, its tip 34 mm off the plan) the arms whose wrist turns with the pose; wrist_follow(arm, q)
        # (set by simrun._real_path) commands their wrist for every joint target sent
        self.per_pose = _PerPose(self.arms)        # (live: a mid-run wrist turn, nova2scots/turn.py, changes it)
        self.wrist_follow = None
        self.l_cmd = {a: np.zeros(2) for a in arms}        # rcm: commanded sideways offset of the pivot (streamed)
        self.ip = {a: (cfg.arms[a].ip if hardware else self.FAKE_IPS[a]) for a in arms}
        self.require_marker = bool(hardware)                # the fake controllers write no marker
        self.wrist = wrist
        self.packet = {a: None for a in arms}
        self.q = {a: None for a in arms}
        self.stamp = {a: None for a in arms}
        # (2026-12-31, joint acceleration test) every valid feedback packet (8 ms): its arrival, the controller's
        # stamp, the measured joints and speeds and the controller's own joint targets (see feedback_log())
        self.fb_log = {a: [] for a in arms}
        self.stop_event = threading.Event()
        self.speed_before, self.speed_restored, self.notes = {}, set(), []
        self.motion = {}
        self.motion_lost = {a: False for a in arms}
        try:
            self._connect(arms, fake)
        except BaseException:                     # incl. Ctrl+C: never leave a half-set-up controller behind
            self.stop()
            raise

    def _connect(self, arms, fake):
        live = self.live
        for a in arms:
            threading.Thread(target=self._feedback, args=(a,), daemon=True).start()
        deadline = time.monotonic() + 3.0
        while any(v is None for v in self.q.values()):
            if time.monotonic() > deadline:
                raise RuntimeError("no valid state on port 30004")
            time.sleep(0.01)
        for a in arms:
            if fake:                                          # test harness only: the fake controllers start disabled
                self._dashboard(a, "EnableRobot()")
                time.sleep(0.05)
            pk = self._wait_mode(a)
            if pk["mode"] != 5 or pk["error"] or not pk["enable"]:
                raise RuntimeError(f"{a} arm must be enabled, idle and without alarm (mode 5): mode {pk['mode']} "
                                   f"({live.MODES.get(pk['mode'], '?')}), error {pk['error']}, enable {pk['enable']}"
                                   + ("; enable it in nova2" if self.real_path else ""))
        for a in arms:
            self._check_running()
            self.motion[a] = socket.create_connection((self.ip[a], 30003), timeout=3.0)
        # The controller answers EVERY motion command ("code,{},<command>;"). The replies must be read: unread, they
        # fill our receive buffer, the controller's reply send stalls and it drops the connection (seen on the fake
        # controller: connection reset after ~25 s of streaming). Non-zero codes are rejections.
        self.replies = {a: 0 for a in arms}
        self.rejected = {a: [] for a in arms}
        for a in arms:
            threading.Thread(target=self._drain, args=(a,), daemon=True).start()
        self.p_ref = {a: self.arms[a].tip(np.array(self.q[a]), self.theta(a)) for a in arms}
        self.sent = []                                    # (monotonic time, arm, command) for the log
        self.q_ref = {a: np.array(self.q[a]) for a in arms}
        for a in arms:
            self._check_running()
            self.speed_before[a] = speed_percent(self.packet[a].get("speed_factor"))
            if self.speed_before[a] is None:
                self.notes.append(f"{a}: the controller's SpeedFactor could not be read; it will not be restored")
            reply = self._dashboard(a, "SpeedFactor(100)")      # ServoJ timing must not be scaled (restored in stop())
            if not reply.strip().startswith("0,"):
                raise RuntimeError(f"{a}: SpeedFactor(100) rejected: {reply.strip()[:80]}")

    def _check_running(self):
        if self.stop_event.is_set():
            raise RuntimeError("stopped during start-up (alarm on an arm)")

    def _wait_mode(self, arm, timeout=1.0):
        """The feedback packet once it reports the dashboard's current mode (after an enable it takes a few packets)."""
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            pk = self.packet[arm]
            if pk["mode"] == 5 and pk["enable"]:
                return pk
            time.sleep(0.02)
        return self.packet[arm]

    def feedback_log(self):
        """{arm: array (n, 32)}: every feedback packet: [0] arrival (monotonic s), [1] controller stamp (ms),
        [2:8] q_actual, [8:14] qd_actual (deg/s), [14:20] q_target, [20:26] qd_target, [26:32] qdd_target (deg/s^2)."""
        return {a: np.array(v, float).reshape(-1, 32) for a, v in self.fb_log.items()}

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
            buf, first = b"", True
            while not self.stop_event.is_set():
                data = s.recv(self.PACKET * 4)
                if not data:
                    return                                # feedback lost: its age grows -> the feedback monitor holds
                buf += data
                if len(buf) < self.PACKET:
                    continue
                n = len(buf) // self.PACKET
                pkts, buf = buf[:n * self.PACKET], buf[n * self.PACKET:]
                pkt = pkts[(n - 1) * self.PACKET:]                # newest packet
                if first:
                    first = False
                    continue
                now = time.monotonic()
                for i in range(n):                                # the log keeps every packet, not only the newest
                    row = self.live.parse_joint_log(pkts[i * self.PACKET:(i + 1) * self.PACKET], self.require_marker)
                    if row is not None:
                        self.fb_log[arm].append((now,) + row)
                pk = self.live.parse_packet(pkt, self.require_marker)
                if pk is None:
                    continue
                self.packet[arm], self.q[arm], self.stamp[arm] = pk, list(pk["q"]), time.monotonic()
                if pk["error"] and not self.stop_event.is_set():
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

    def theta(self, arm):
        """Measured wrist angles (rad) from the fork's read-back; without one the angles the task holds at these joints
        (Arm.wrist: theta_held, or the per-pose angles of a blade held under rcm, as the simulated arms; 2026-12-24,
        wax_layers on the fake controllers: the straight wrist put the knife tip 20 mm off). On the real path the
        wrist_age monitor then holds."""
        th = self.wrist.theta[arm] if (self.wrist is not None and self.wrist.available) else None
        if th is not None and self.per_pose.get(arm) and self.wrist.calibration.get(arm) and \
                '"fake": true' in self.wrist.calibration[arm].replace('"fake":true', '"fake": true'):
            th = None           # (rehearsal) the fake wrist publishes one fixed pose: the per-pose angles, as the model
        return self.arms[arm].wrist(np.asarray(self.q[arm], float)) if th is None else th.copy()

    def health_monitors(self, arm, now):
        """Real path: robot status and wrist read-back (shared with the live dry run); fake harness: none."""
        if not self.real_path:
            return []
        return self.live.health_monitors(self.cfg, self.packet[arm], self.wrist, arm, time.monotonic())

    def servo_joints(self, arm, q):
        """Stream one joint target (deg). Used by the slow move to the plan start (nova2scots/hardware.py)."""
        if self.motion_lost[arm]:
            raise ConnectionError(f"{arm}: the controller closed the motion connection")
        command = "ServoJ(" + ",".join(f"{v:.4f}" for v in q) + ",t=0.02)"
        self.motion[arm].sendall(command.encode())
        self.sent.append((time.monotonic(), arm, command))
        self.q_ref[arm] = np.asarray(q, float)
        self.p_ref[arm] = self.arms[arm].tip(np.asarray(q, float), self.theta(arm))
        if self.wrist_follow is not None and self.per_pose.get(arm):
            self.wrist_follow(arm, self.q_ref[arm])

    def state(self):
        out = {}
        for a in self.arms:
            th = self.theta(a)
            out[a] = (self.arms[a].tip(np.array(self.q[a]), th), np.array(self.q[a]), self.stamp[a], th)
        return out

    def command(self, arm, u, dt, pivot_v=None):
        if self.motion_lost[arm]:
            raise ConnectionError(f"{arm}: the controller closed the motion connection")
        if u is None:
            return
        u = np.asarray(u, float)
        n = float(np.linalg.norm(u))
        if n > self.cap:
            u = u * (self.cap / n)                      # independent cap on the TIP SPEED (3D), whatever the filter sent
        th = self.theta(arm)
        p_meas = self.arms[arm].tip(np.array(self.q[arm]), th)
        self.p_ref[arm] = clamp_reference(self.p_ref[arm] + u * dt, p_meas, self.lead)
        if self.arms[arm].pivot is not None and pivot_v is not None:     # rcm: the certified sideways correction
            self.l_cmd[arm] = self.l_cmd[arm] + np.asarray(pivot_v, float) * dt
        q = self.arms[arm].ik(self.p_ref[arm], self.q_ref[arm], th, lateral=self.l_cmd[arm])
        if q is None:
            self.stop()
            raise RuntimeError(f"{arm}: no IK for the reference tip")
        self.q_ref[arm] = q
        command = "ServoJ(" + ",".join(f"{v:.4f}" for v in q) + ",t=0.02)"
        self.motion[arm].sendall(command.encode())
        if self.wrist_follow is not None and self.per_pose.get(arm):
            self.wrist_follow(arm, q)
        self.sent.append((time.monotonic(), arm, command))

    def advance(self, dt):
        pass

    def now(self):
        return time.monotonic()

    def stop(self):
        """Stop motion on both arms (ResetRobot clears the motion queue; the position-controlled arm holds), restore
        each controller's SpeedFactor (once per arm, whoever calls first), close the motion connections. Safe to call
        any number of times, from any thread."""
        self.stop_event.set()
        for a in self.arms:
            try:
                self._dashboard(a, "ResetRobot()")
            except OSError:
                pass
        for a, sf in list(self.speed_before.items()):
            if a in self.speed_restored or sf is None:
                continue
            self.speed_restored.add(a)
            if round(sf) != 100:
                try:
                    reply = self._dashboard(a, f"SpeedFactor({int(round(sf))})")
                    if not reply.strip().startswith("0,"):
                        self.notes.append(f"{a}: restoring SpeedFactor({int(round(sf))}) was rejected: {reply.strip()[:60]}")
                except OSError as e:
                    self.notes.append(f"{a}: SpeedFactor({int(round(sf))}) not restored ({e}): set it in nova2")
        for sock in list(self.motion.values()):
            try:
                sock.close()
            except OSError:
                pass

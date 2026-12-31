"""
Live robot / instrument I/O, DRY RUN ONLY (Block 5): read both Nova 2 arms and both instrument wrists, run the full
safety runtime on the live state, and log the ServoJ commands that WOULD be sent. Nothing is ever sent:

    - arms: only the feedback port 30004 (read) and the read-only dashboard queries in READ_ONLY_QUERIES on 29999.
      The motion port 30003 is never opened (it takes ONE client, a new connection drops the teleop driver's), and
      no dashboard command that changes state (EnableRobot, SpeedFactor, ClearError, ...) can be sent from here.
    - instruments: subscribe to the fork's /instrument/<arm>/joint_states (sensor_msgs/JointState: roll, pitch, yaw
      in rad, jaw open fraction; straight = 0 after trim) and the latched /instrument/<arm>/calibration. These exist
      only while the fork's gripper node runs (davinci_instrument_control, e.g. wrist_mode:=locked holds the wrist
      straight); this module never publishes to the instrument.

    robot = LiveRobot(cfg, ips={"right": ..., "left": ...}, require_marker=True)
    robot.state() / robot.now() / robot.command(arm, u, dt) (logged only) / robot.health_monitors(arm, now)

Packet layout (1440 bytes, little-endian, every 8 ms; fork docs/hardware.md, nova2_shell.py): 0 length, 24 mode,
32 controller timestamp, 48 marker 0x0123456789ABCDEF, 432 q_actual (6 doubles, deg), 1025 brake, 1026 enable,
1028 running, 1029 error. Modes: 4 disabled, 5 enabled (idle), 7 running, 9 error, 3 power off.
"""

import re
import socket
import struct
import threading
import time

import numpy as np

from .arm import Arm
from .monitors import MonitorResult, Response, _result

PACKET = 1440
MARKER = 0x0123456789ABCDEF
READ_ONLY_QUERIES = ("RobotMode()", "GetErrorID()", "GetAngle()", "GetPose()")
MODES = {1: "init", 2: "brake open", 3: "power off", 4: "disabled", 5: "enabled", 6: "drag", 7: "running",
         8: "recording", 9: "ERROR", 10: "paused", 11: "jogging"}
OK_MODES = (5, 7)
PORTS = {"dashboard": 29999, "motion": 30003, "feedback": 30004}
RESYNC_AFTER = 10                 # invalid feedback packets in a row -> reconnect (realigns the 1440-byte framing)


def dashboard_query(ip, query, timeout=1.0):
    """A read-only dashboard query. Anything that is not in READ_ONLY_QUERIES is refused here."""
    if query not in READ_ONLY_QUERIES:
        raise PermissionError(f"dry run: dashboard command {query!r} refused (read-only queries: {READ_ONLY_QUERIES})")
    with socket.create_connection((ip, PORTS["dashboard"]), timeout=timeout) as s:
        s.sendall(query.encode())
        return s.recv(4096).decode(errors="ignore")


def parse_mode(reply):
    m = re.search(r"\{(-?\d+)\}", reply)
    return int(m.group(1)) if m else None


def parse_packet(pkt, require_marker=True):
    """dict of the fields used here, or None when the packet is not valid."""
    if len(pkt) != PACKET or struct.unpack_from("<H", pkt, 0)[0] != PACKET:
        return None
    marker_ok = struct.unpack_from("<Q", pkt, 48)[0] == MARKER
    if require_marker and not marker_ok:
        return None
    brake, enable, _drag, running, error = struct.unpack_from("<5b", pkt, 1025)
    if any(v not in (0, 1) for v in (enable, running, error)):
        return None
    q = np.array(struct.unpack_from("<6d", pkt, 432))
    if not np.all(np.isfinite(q)):
        return None
    return {"mode": struct.unpack_from("<Q", pkt, 24)[0], "ctrl_stamp": struct.unpack_from("<Q", pkt, 32)[0],
            "speed_factor": struct.unpack_from("<d", pkt, 64)[0],
            "q": q, "enable": enable, "running": running,
            "error": error, "brake": brake, "marker_ok": marker_ok}


def parse_joint_log(pkt, require_marker=True):
    """(controller stamp ms, *q_actual, *qd_actual, *q_target, *qd_target, *qdd_target) of one packet, or None.
    Offsets (Dobot TCP/IP feedback): 192 QTarget, 240 QDTarget, 288 QDDTarget, 432 QActual, 480 QDActual
    (6 doubles each, deg, deg/s, deg/s^2). 432 is the q_actual used above."""
    if len(pkt) != PACKET or struct.unpack_from("<H", pkt, 0)[0] != PACKET:
        return None
    if require_marker and struct.unpack_from("<Q", pkt, 48)[0] != MARKER:
        return None
    vals = (struct.unpack_from("<6d", pkt, 432) + struct.unpack_from("<6d", pkt, 480) + struct.unpack_from("<6d", pkt, 192)
            + struct.unpack_from("<6d", pkt, 240) + struct.unpack_from("<6d", pkt, 288))
    if not np.all(np.isfinite(vals[:6])):
        return None
    return (float(struct.unpack_from("<Q", pkt, 32)[0]),) + tuple(float(v) for v in vals)


class ArmReader:
    """Feedback reader for one arm (port 30004, read only). Keeps the newest valid packet + its arrival time
    (monotonic); reconnects after a break."""

    def __init__(self, name, ip, require_marker=True):
        self.name, self.ip, self.require_marker = name, ip, require_marker
        self.latest, self.arrival = None, None
        self.packets, self.rejected, self.connected, self.error = 0, 0, False, ""
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while not self.stop_event.is_set():
            try:
                with socket.create_connection((self.ip, PORTS["feedback"]), timeout=1.0) as s:
                    self.connected, buf, first, bad_in_a_row = True, b"", True, 0
                    while not self.stop_event.is_set():
                        data = s.recv(PACKET * 4)
                        if not data:
                            raise ConnectionError("feedback closed")
                        buf += data
                        if len(buf) < PACKET:
                            continue
                        n = len(buf) // PACKET
                        pkt, buf = buf[(n - 1) * PACKET:n * PACKET], buf[n * PACKET:]     # newest complete packet
                        if first:                                     # the first frame may be partial: dropped
                            first = False
                            continue
                        p = parse_packet(pkt, self.require_marker)
                        if p is None:
                            self.rejected += 1
                            bad_in_a_row += 1
                            if bad_in_a_row >= RESYNC_AFTER:          # misaligned stream: reconnect to realign
                                raise ConnectionError(f"{bad_in_a_row} invalid packets in a row: reconnecting")
                            continue
                        bad_in_a_row = 0
                        self.latest, self.arrival = p, time.monotonic()
                        self.packets += 1
            except OSError as e:
                self.connected, self.error = False, f"{type(e).__name__}: {e}"
                self.stop_event.wait(0.5)

    def close(self):
        self.stop_event.set()


class WristReader:
    """Subscribes to /instrument/<arm>/joint_states and /calibration (rclpy; ROS 2 Humble sourced). Without rclpy
    the wrists are reported as unavailable (the wrist-age monitor then holds)."""

    def __init__(self, arms):
        self.arms = list(arms)
        self.theta = {a: None for a in self.arms}
        self.jaw = {a: None for a in self.arms}
        self.arrival = {a: None for a in self.arms}
        self.same = {a: 0 for a in self.arms}           # consecutive identical messages (a frozen publisher)
        self.messages = {a: 0 for a in self.arms}
        self.invalid = {a: 0 for a in self.arms}         # messages with NaN / inf angles (ignored)
        self.calibration = {a: None for a in self.arms}
        self.available, self.error = False, ""
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, QoSProfile
            from sensor_msgs.msg import JointState
            from std_msgs.msg import String
        except ImportError as e:
            self.error = f"rclpy not importable ({e}); source /opt/ros/humble/setup.bash"
            return
        if not rclpy.ok():
            rclpy.init()
        self.rclpy = rclpy
        self.node = Node("nova2scots_wrist_reader")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for a in self.arms:
            self.node.create_subscription(JointState, f"/instrument/{a}/joint_states",
                                          lambda m, a=a: self._joint_states(a, m), 10)
            self.node.create_subscription(String, f"/instrument/{a}/calibration",
                                          lambda m, a=a: self.calibration.__setitem__(a, m.data), latched)
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()
        self.available = True

    def _spin(self):
        try:
            self.executor.spin()
        except Exception as e:                       # noqa: BLE001  (reported, the monitors then hold)
            self.error = f"{type(e).__name__}: {e}"
            self.available = False

    def _joint_states(self, arm, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        try:
            theta = np.array([msg.position[idx["roll"]], msg.position[idx["pitch"]], msg.position[idx["yaw"]]], float)
        except (KeyError, IndexError):
            return
        if not np.all(np.isfinite(theta)):
            self.invalid[arm] += 1
            return
        if self.theta[arm] is not None and np.array_equal(theta, self.theta[arm]):
            self.same[arm] += 1
        else:
            self.same[arm] = 0
        self.theta[arm] = theta
        self.jaw[arm] = msg.position[idx["jaw"]] if "jaw" in idx and idx["jaw"] < len(msg.position) else None
        self.arrival[arm] = time.monotonic()
        self.messages[arm] += 1

    def close(self):
        if self.available:
            self.executor.shutdown()
            self.node.destroy_node()
            self.rclpy.try_shutdown()


def health_monitors(cfg, packet, wrist, arm, now_monotonic):
    """Monitors on live I/O (dry run AND real arms): robot status (mode / error / enable from the feedback) -> HOLD;
    wrist read-back age -> HOLD (the tip can be up to 42 mm off with an unknown wrist); HOLD until the instrument's
    latched calibration message has arrived (the angles are "straight = 0" only after the trim); no wrist reader at
    all -> HOLD."""
    p = packet
    bad = p["mode"] not in OK_MODES or p["error"] or not p["enable"]
    why = f"mode {p['mode']} ({MODES.get(p['mode'], '?')})" + (", error flag" if p["error"] else "") + \
          ("" if p["enable"] else ", not enabled")
    out = [_result("robot_status", bad, p["mode"], 5, Response.HOLD, why if bad else "")]
    if wrist is None or not wrist.available:
        out.append(MonitorResult("wrist_age", False, float("inf"), cfg.timing.wrist_max_age, Response.HOLD,
                                 wrist.error if wrist else "wrist read-back disabled"))
        return out
    arr = wrist.arrival[arm]
    age = float("inf") if arr is None else now_monotonic - arr
    # (identical consecutive values are NOT a fault: a wrist held straight reads the same encoder counts)
    note = ("no wrist read-back yet" if arr is None else "wrist read-back stale" if not age <= cfg.timing.wrist_max_age
            else "no instrument calibration message (angles not trusted)" if not wrist.calibration[arm] else "")
    out.append(_result("wrist_age", bool(note), age, cfg.timing.wrist_max_age, Response.HOLD, note))
    return out


class LiveRobot:
    """The runtime's robot interface on the live arms, DRY RUN: state from the feedback + wrist read-back, commands
    turned into the ServoJ strings a hardware run would stream and logged (self.sent), never sent."""

    def __init__(self, cfg, ips, require_marker=True, wrist=True, wait=3.0):
        self.cfg = cfg
        self.arms = {a: Arm(cfg, a) for a in ips}
        self.ips = dict(ips)
        self.readers = {a: ArmReader(a, ip, require_marker) for a, ip in ips.items()}
        self.wrist = None
        self.dashboard = {a: {"mode": None, "error_id": "", "t": None} for a in ips}
        self.stop_event = threading.Event()
        try:
            self.wrist = WristReader(ips) if wrist else None
        except Exception:
            self.close()
            raise
        self.sent = []
        self.p_ref, self.q_ref = {}, {}
        deadline = time.monotonic() + wait
        while any(r.latest is None for r in self.readers.values()) and time.monotonic() < deadline:
            time.sleep(0.02)
        missing = [a for a, r in self.readers.items() if r.latest is None]
        if missing:
            self.close()
            raise RuntimeError(f"no valid feedback on port 30004 from {missing} "
                               f"({', '.join(self.readers[a].error or f'{self.readers[a].rejected} packets rejected' for a in missing)})")
        self.poll_dashboard()
        # status queries in their own thread (a slow / unreachable dashboard must never block the control loop)
        threading.Thread(target=self._dashboard_loop, daemon=True).start()

    def _dashboard_loop(self, period=0.5):
        while not self.stop_event.wait(period):
            self.poll_dashboard()

    # ---- read side ----
    def theta(self, arm):
        """Measured wrist angles (rad); straight (0) with no read-back, which the wrist-age monitor turns into HOLD."""
        th = self.wrist.theta[arm] if self.wrist is not None else None
        return self.arms[arm].theta_held.copy() if th is None else th.copy()

    def state(self):
        out = {}
        for a, r in self.readers.items():
            p = r.latest
            th = self.theta(a)
            out[a] = (self.arms[a].tip(p["q"], th), p["q"].copy(), r.arrival, th)
        return out

    def now(self):
        return time.monotonic()

    def poll_dashboard(self):
        """Read-only status queries (RobotMode, GetErrorID); call at a low rate (e.g. 2 Hz)."""
        for a, ip in self.ips.items():
            try:
                mode = parse_mode(dashboard_query(ip, "RobotMode()"))
                err = dashboard_query(ip, "GetErrorID()")
                self.dashboard[a] = {"mode": mode, "error_id": err.strip(), "t": time.monotonic()}
            except OSError as e:
                self.dashboard[a] = {"mode": None, "error_id": f"{type(e).__name__}: {e}", "t": time.monotonic()}

    def health_monitors(self, arm, now):
        return health_monitors(self.cfg, self.readers[arm].latest, self.wrist, arm, self.now())

    # ---- command side: logged only ----
    def command(self, arm, u, dt):
        """What a hardware run would stream for velocity u: the ServoJ string, LOGGED, NEVER SENT."""
        if u is None:
            return
        cap = float(self.cfg.safety.hardware_speed_cap)
        u = np.asarray(u, float)
        n = float(np.linalg.norm(u))
        if n > cap:
            u = u * (cap / n)                           # cap on the tip speed (3D), as on the real arms
        q_meas = self.readers[arm].latest["q"]
        th = self.theta(arm)
        if arm not in self.p_ref:
            self.p_ref[arm], self.q_ref[arm] = self.arms[arm].tip(q_meas, th), q_meas.copy()
        from .robot_io import clamp_reference, lead_limit
        p_meas = self.arms[arm].tip(q_meas, th)
        self.p_ref[arm] = clamp_reference(self.p_ref[arm] + u * dt, p_meas, lead_limit(self.cfg))
        q = self.arms[arm].ik(self.p_ref[arm], self.q_ref[arm], th)
        if q is None:
            self.sent.append((time.monotonic(), arm, "NO IK (would stop)"))
            return
        self.q_ref[arm] = q
        self.sent.append((time.monotonic(), arm, "ServoJ(" + ",".join(f"{v:.4f}" for v in q) + ",t=0.02)  [NOT SENT]"))

    def advance(self, dt):
        pass

    def stop(self):
        """Nothing to stop: nothing was ever sent."""

    def close(self):
        self.stop_event.set()
        for r in self.readers.values():
            r.close()
        if self.wrist is not None:
            self.wrist.close()

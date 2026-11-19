"""
Instrument wrist / jaw commands for the real-arm path (T8 and later wrist tasks; 2026-11-19).

The fork's gripper nodes (davinci_instrument_control) follow the master console topics in wrist_mode full:
/master/<arm>/pose (a quaternion relative to a home they capture from the first ~1.8 s) and /master/<arm>/gripper
(jaw % open; the knife node keeps its jaws closed). This class stands in for the console, as scripts/wrist_pose.py:

    cmd = InstrumentCommander(["right", "left"])   # unlocks the boards, sends the home for 2.5 s
    cmd.set("right", wrist_deg=(80, 10, -58))      # ramps at 15 deg/s (jaw %/s)
    cmd.wait_reached(timeout=15)
    cmd.set("left", jaw=60)
    cmd.close()                                    # ramps both back to straight / closed, then stops

The arm model and the safety controllers assume the HELD wrist (arms.<arm>.held_wrist_deg) for the whole task; the
wrist read-back (/instrument/<arm>/joint_states) is checked against it before streaming (verify_held) and by the
wrist monitor while streaming. Jaw opening does not move the tip model.
"""

import math
import sys
import threading
import time
from pathlib import Path

FORK = Path.home() / "nova2-dual-arm-teleop" / "ros2_ws" / "src" / "davinci_instrument_control"
SIGNS = {"right": (-1.0, +1.0, -1.0), "left": (-1.0, -1.0, +1.0)}   # CONSOLE_*_SIGN (fork 29c34bb)
BOARDS = {"right": (0x0A, 0x0B), "left": (0x08, 0x09)}
LIMITS = (300.0, 65.0, 87.5)
RATE_HZ = 100.0
HOME_S = 2.5


def _ok():
    if str(FORK) not in sys.path:
        sys.path.insert(0, str(FORK))
    from davinci_instrument_control import orientation_kinematics as ok
    return ok


def _axis_quat(axis, deg):
    h = math.radians(deg) / 2.0
    v = [0.0, 0.0, 0.0]
    v["xyz".index(axis)] = math.sin(h)
    return (v[0], v[1], v[2], math.cos(h))


def master_quaternion(arm, roll, pitch, yaw):
    """Console quaternion (identity home) that the fork's node maps to (roll, pitch, yaw) deg (round-trip checked)."""
    ok = _ok()
    sr, sp, sy = SIGNS[arm]
    inst = ok.multiply_quaternions(ok.multiply_quaternions(_axis_quat("z", roll / sr), _axis_quat("x", pitch / sp)),
                                   _axis_quat("y", yaw / sy))
    basis = ok.normalize_quaternion(ok.MASTER_TO_INSTRUMENT_QUATERNION)
    q = ok.multiply_quaternions(ok.multiply_quaternions(ok.inverse_quaternion(basis), inst), basis)
    back = ok.master_quaternion_to_instrument_joint_angles((0.0, 0.0, 0.0, 1.0), q, None)
    got = tuple(s * a for s, a in zip(SIGNS[arm], back))
    if any(abs(math.remainder(g - w, 360.0)) > 1e-6 for g, w in zip(got, (roll, pitch, yaw))):
        raise ValueError(f"wrist mapping check failed: wanted {(roll, pitch, yaw)}, the node would see {got}")
    return q


def unlock_boards(arms):
    """The boards start LOCKED after a power cycle and ignore position commands; the gripper nodes never unlock them.
    Raw SocketCAN (no python-can needed): extended id 0x1000 | board, 8 zero bytes (fork can_utils.unlock_rotation)."""
    import socket
    import struct
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        s.bind(("can0",))
        for a in arms:
            for b in BOARDS[a]:
                s.send(struct.pack("=IB3x8s", (0x1000 | b) | socket.CAN_EFF_FLAG, 8, bytes(8)))
    finally:
        s.close()


class InstrumentCommander:
    def __init__(self, arms, speed_deg_s=15.0, log=print):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import Float32
        self.arms, self.log = list(arms), log
        self.step = speed_deg_s / RATE_HZ
        self.jaw_step = 100.0 / RATE_HZ                      # %/tick: full open / close in 1 s (2026-11-20: 15 %/s was
                                                             # too slow, the jaws were still closing when the knife came)
        self.cur = {a: [0.0, 0.0, 0.0, 0.0] for a in self.arms}
        self.target = {a: [0.0, 0.0, 0.0, 0.0] for a in self.arms}
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        unlock_boards(self.arms)
        if not rclpy.ok():
            rclpy.init()
        self._rclpy, self._Pose, self._F32 = rclpy, PoseStamped, Float32
        self.node = rclpy.create_node("nova2scots_instrument_cmd")
        self.pub = {a: (self.node.create_publisher(PoseStamped, f"/master/{a}/pose", 10),
                        self.node.create_publisher(Float32, f"/master/{a}/gripper", 10)) for a in self.arms}
        t_end = time.monotonic() + HOME_S
        while time.monotonic() < t_end:                     # the nodes capture this as their home
            for a in self.arms:
                self._send(a, (0.0, 0.0, 0.0, 1.0), 0.0)
            time.sleep(1.0 / RATE_HZ)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        log(f"  instruments: boards unlocked, console home sent ({', '.join(self.arms)})")

    def _send(self, arm, q, jaw):
        m = self._Pose()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
        self.pub[arm][0].publish(m)
        self.pub[arm][1].publish(self._F32(data=float(jaw)))

    def _run(self):
        while not self.stop_event.is_set():
            with self.lock:
                for a in self.arms:
                    for i in range(4):
                        st = self.jaw_step if i == 3 else self.step     # the jaw follows the plan's 1 s open / close
                        self.cur[a][i] += max(-st, min(st, self.target[a][i] - self.cur[a][i]))
                    self._send(a, master_quaternion(a, *self.cur[a][:3]), self.cur[a][3])
            time.sleep(1.0 / RATE_HZ)

    def set(self, arm, wrist_deg=None, jaw=None):
        with self.lock:
            if wrist_deg is not None:
                w = [float(v) for v in wrist_deg]
                if any(abs(v) > lim for v, lim in zip(w, LIMITS)):
                    raise ValueError(f"{arm} wrist {w} beyond the node limits {LIMITS}")
                self.target[arm][:3] = w
            if jaw is not None:
                self.target[arm][3] = max(0.0, min(100.0, float(jaw)))

    def reached(self):
        with self.lock:
            return all(abs(c - t) < 1e-6 for a in self.arms for c, t in zip(self.cur[a], self.target[a]))

    def wait_reached(self, timeout=30.0):
        end = time.monotonic() + timeout
        while not self.reached() and time.monotonic() < end:
            time.sleep(0.05)
        return self.reached()

    def close(self, timeout=30.0):
        """Ramp every arm back to straight / closed, then stop publishing."""
        try:
            for a in self.arms:
                self.set(a, (0.0, 0.0, 0.0), 0.0)
            self.wait_reached(timeout)
        finally:
            self.stop_event.set()
            self.thread.join(timeout=1.0)
            self.node.destroy_node()


def verify_held(wrist_reader, arms_deg, tol_deg=3.0, timeout=5.0):
    """Wait until the wrist read-back matches the held angles (deg); returns {arm: max error deg} (raises if not)."""
    end = time.monotonic() + timeout
    err = {}
    while time.monotonic() < end:
        err = {}
        for a, want in arms_deg.items():
            th = wrist_reader.theta.get(a)
            err[a] = float("inf") if th is None else max(
                abs(math.remainder(math.degrees(float(m)) - w, 360.0)) for m, w in zip(th[:3], want))
        if all(e <= tol_deg for e in err.values()):
            return err
        time.sleep(0.1)
    raise RuntimeError(f"the instrument wrists did not reach the held pose (error deg {err}, limit {tol_deg}): run the "
                       "fork's gripper nodes in wrist_mode full (they ignore commands in locked mode)")

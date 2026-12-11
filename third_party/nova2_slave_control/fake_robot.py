"""
Fake Nova 2 controllers for testing without hardware.

Serves, for each arm in the robots file (default config/robots_sim.yaml):
    29999 dashboard  - RobotMode, GetErrorID, GetAngle, GetPose, PowerOn, EnableRobot,
                       DisableRobot, ClearError, ResetRobot, EmergencyStop, SpeedFactor,
                       StartDrag/StopDrag, Tool, User, SetCollisionLevel, SetPayload, DO, DI
    30003 motion     - JointMovJ, MovJ, MovL, RelMovLUser, RelMovLTool, RelJointMovJ,
                       ServoJ, ServoP, MoveJog, Sync   (one client at a time, like the robot)
    30004 feedback   - 1440-byte state packet every 8 ms (same layout as the V3 firmware)

Behaviour copied from the real controllers:
    - modes 3 power off, 4 disabled, 5 enabled, 6 drag, 7 running, 9 error
    - EmergencyStop -> power off + alarm 116 (optionally latched for N seconds)
    - Cartesian target without IK solution, or near the wrist singularity -> alarm 17
    - after an alarm the motion queue stays stopped (run_queued = 0) until ResetRobot

Usage:
    ros2 run nova2_slave_control fake_robot                 # both arms from robots_sim.yaml
    ros2 run nova2_slave_control fake_robot --estop-latch 30
then run the tools with  NOVA2_ROBOTS=<...>/robots_sim.yaml
"""

import argparse
import math
import re
import socket
import struct
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import yaml

from . import kinematics as kin
from . import pose_math as pm


PACKET = 1440
PERIOD = 0.008
JOINT_SPEED_MAX = 120.0      # deg/s at 100 %
JOG_SPEED_JOINT = 30.0       # deg/s at 100 %
JOG_SPEED_LINEAR = 100.0     # mm/s at 100 %
SINGULAR_DEG = 3.0


def _num(text):
    try:
        return float(text)
    except ValueError:
        return None


def parse(command):
    """'MovL(1,2,3,User=0)' -> ('MovL', [1.0, 2.0, 3.0], {'User': 0.0})"""
    match = re.match(r"\s*([A-Za-z]\w*)\s*\((.*)\)\s*;?\s*$", command)
    if not match:
        return command.strip(), [], {}
    name, inner = match.group(1), match.group(2)
    args, kwargs = [], {}
    for part in [p.strip() for p in inner.split(",") if p.strip()]:
        if "=" in part:
            key, value = part.split("=", 1)
            kwargs[key.strip()] = _num(value.strip())
        else:
            args.append(_num(part) if _num(part) is not None else part)
    return name, args, kwargs


class SimArm:
    def __init__(self, name, start_joints, estop_latch_s=0.0):
        self.name = name
        self.lock = threading.RLock()
        self.q = np.array(start_joints, dtype=float)
        self.mode = 4
        self.alarms = []
        self.speed = 5
        self.user = self.tool = 0
        self.queue = deque()
        self.run_queued = True
        self.target = None          # joint target of the current move
        self.servo_target = None    # streamed target (ServoJ / ServoP)
        self.jog = None             # (axis, sign)
        self.estop_latch_s = estop_latch_s
        self.estop_time = None
        self.power_on_at = None
        self.motion_client = None

    # ----- helpers -----

    def flange_pose(self):
        return pm.matrix_to_pose(kin.flange_pose(self.q))

    def raise_alarm(self, alarm_id):
        if alarm_id not in self.alarms:
            self.alarms.append(alarm_id)
        self.mode = 9
        self.queue.clear()
        self.target = self.servo_target = self.jog = None
        self.run_queued = False

    def ik(self, pose):
        if abs(self.q[4]) < SINGULAR_DEG:
            return None
        return kin.ik(pm.pose_to_matrix(pose), self.q)

    # ----- dashboard -----

    def dashboard(self, command):
        name, args, kwargs = parse(command)
        with self.lock:
            ok = lambda body="": f"0,{{{body}}},{command};"
            if name == "RobotMode":
                return ok(self.mode)
            if name == "GetErrorID":
                return ok("[" + ",".join(["[" + ",".join(map(str, self.alarms)) + "]"] + ["[]"] * 6) + "]")
            if name == "GetAngle":
                return ok(",".join(f"{v:.6f}" for v in self.q))
            if name == "GetPose":
                return ok(",".join(f"{v:.6f}" for v in self.flange_pose()))
            if name == "ClearError":
                latched = (116 in self.alarms and self.estop_time is not None
                           and time.monotonic() - self.estop_time < self.estop_latch_s)
                if not latched:
                    self.alarms = []
                    if self.mode == 9:
                        self.mode = 5
                return ok()
            if name == "PowerOn":
                if self.mode == 3 and not self.alarms:
                    self.power_on_at = time.monotonic() + 2.0
                return ok()
            if name == "EnableRobot":
                if self.mode == 4 and not self.alarms:
                    self.mode = 5
                return ok()
            if name == "DisableRobot":
                if self.mode in (5, 6, 7):
                    self.mode = 4
                    self.queue.clear()
                    self.target = self.servo_target = self.jog = None
                return ok()
            if name == "ResetRobot":
                self.queue.clear()
                self.target = self.servo_target = self.jog = None
                self.run_queued = True
                if self.mode == 7:
                    self.mode = 5
                return ok()
            if name == "EmergencyStop":
                if args:
                    return f"-20000,{{}},{command};"   # like the real firmware
                self.mode = 3
                self.alarms = [116]
                self.estop_time = time.monotonic()
                self.queue.clear()
                self.target = self.servo_target = self.jog = None
                return ok()
            if name == "SpeedFactor":
                self.speed = int(max(1, min(100, args[0] if args else 100)))
                return ok()
            if name == "StartDrag":
                if self.mode == 5:
                    self.mode = 6
                return ok()
            if name == "StopDrag":
                if self.mode == 6:
                    self.mode = 5
                return ok()
            if name in ("Tool", "User"):
                setattr(self, name.lower(), int(args[0]) if args else 0)
                return ok()
            if name in ("SetCollisionLevel", "SetPayload", "DO", "ToolDO", "AccJ", "AccL", "SpeedJ", "SpeedL"):
                return ok()
            if name == "DI":
                return ok(0)
            return f"-10000,{{}},{command};"

    # ----- motion -----

    def motion(self, command):
        name, args, kwargs = parse(command)
        with self.lock:
            ok = f"0,{{}},{command};"
            if name == "MoveJog":
                if self.mode not in (5, 7):
                    return f"-1,{{}},{command};"
                if not args:
                    self.jog = None
                    return ok
                axis = str(args[0])
                self.jog = (axis[:-1], 1.0 if axis.endswith("+") else -1.0)
                return ok
            if self.mode not in (5, 7):
                return f"-1,{{}},{command};"
            if name == "Sync":
                return ok
            if name == "ServoJ":
                self.servo_target = np.array(args[:6], dtype=float)
                return ok
            if name == "ServoP":
                q = self.ik(args[:6])
                if q is None:
                    self.raise_alarm(17)
                else:
                    self.servo_target = q
                return ok
            if name in ("JointMovJ", "MovJ", "MovL", "RelMovLUser", "RelMovLTool", "RelJointMovJ"):
                self.queue.append((name, args[:6]))
                return ok
            return f"-10000,{{}},{command};"

    def _resolve(self, name, values):
        """Joint target for a queued move, or None (alarm 17)."""
        if name in ("JointMovJ",):
            return np.array(values, dtype=float)
        if name == "RelJointMovJ":
            return self.q + np.array(values, dtype=float)
        pose = self.flange_pose()
        if name in ("MovJ", "MovL"):
            target = values
        else:
            T = pm.pose_to_matrix(pose)
            D = pm.pose_to_matrix(values)
            if name == "RelMovLUser":
                T_new = D @ T
                T_new[:3, 3] = T[:3, 3] + np.array(values[:3])
            else:
                T_new = T @ D
            target = pm.matrix_to_pose(T_new, reference=pose)
        return self.ik(target)

    # ----- simulation step -----

    def step(self, dt):
        with self.lock:
            now = time.monotonic()
            if self.power_on_at and now >= self.power_on_at:
                self.mode, self.power_on_at = 4, None
            if self.mode not in (5, 7):
                return
            max_step = JOINT_SPEED_MAX * self.speed / 100.0 * dt
            if self.jog:
                axis, sign = self.jog
                if axis.startswith("J"):
                    self.q[int(axis[1]) - 1] += sign * JOG_SPEED_JOINT * self.speed / 100.0 * dt
                else:
                    pose = self.flange_pose()
                    index = ["X", "Y", "Z", "Rx", "Ry", "Rz"].index(axis)
                    rate = JOG_SPEED_LINEAR if index < 3 else JOG_SPEED_JOINT
                    pose[index] += sign * rate * self.speed / 100.0 * dt
                    q = self.ik(pose)
                    if q is None:
                        self.raise_alarm(17)
                        return
                    self.q = q
                self.mode = 7
                return
            if self.servo_target is not None:
                delta = self.servo_target - self.q
                self.q += np.clip(delta, -max_step * 4, max_step * 4)
                self.mode = 7 if np.max(np.abs(delta)) > 1e-3 else 5
                return
            if self.target is None and self.queue and self.run_queued:
                name, values = self.queue.popleft()
                target = self._resolve(name, values)
                if target is None:
                    self.raise_alarm(17)
                    return
                self.target = target
            if self.target is not None:
                delta = self.target - self.q
                self.q += np.clip(delta, -max_step, max_step)
                if np.max(np.abs(self.target - self.q)) < 1e-4:
                    self.target = None
                self.mode = 7 if self.target is not None or self.queue else 5
            else:
                self.mode = 5

    def packet(self):
        with self.lock:
            buf = bytearray(PACKET)
            struct.pack_into("<H", buf, 0, PACKET)
            struct.pack_into("<Q", buf, 24, self.mode)
            struct.pack_into("<Q", buf, 32, int(time.monotonic() * 1000))
            struct.pack_into("<d", buf, 64, float(self.speed))
            struct.pack_into("<6d", buf, 432, *self.q)
            pose = self.flange_pose()
            struct.pack_into("<6d", buf, 624, *pose)
            struct.pack_into("<bbb", buf, 1012, self.user, self.tool, int(self.run_queued))
            enabled = self.mode in (5, 6, 7)
            struct.pack_into("<bbbbbb", buf, 1025, 0, int(enabled), int(self.mode == 6),
                             int(self.mode == 7), int(bool(self.alarms)), int(self.jog is not None))
            w, x, y, z = (lambda q: (q[3], q[0], q[1], q[2]))(pm.matrix_to_quat(kin.flange_pose(self.q)[:3, :3]))
            struct.pack_into("<4d", buf, 1384, w, x, y, z)
            return bytes(buf)


class SimServer:
    """Serves one SimArm on (ip, ports)."""

    def __init__(self, arm, ip, ports):
        self.arm, self.ip, self.ports = arm, ip, ports
        self.stop = threading.Event()
        self.sockets = []

    def start(self):
        for kind, handler in (("dashboard", self._dashboard), ("motion", self._motion),
                              ("feedback", self._feedback)):
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind((self.ip, self.ports[kind]))
            srv.listen(8)
            srv.settimeout(0.5)
            self.sockets.append(srv)
            threading.Thread(target=self._accept, args=(srv, handler), daemon=True).start()
        threading.Thread(target=self._simulate, daemon=True).start()
        return self

    def shutdown(self):
        self.stop.set()
        for srv in self.sockets:
            srv.close()

    def _accept(self, srv, handler):
        while not self.stop.is_set():
            try:
                conn, _ = srv.accept()
            except (socket.timeout, OSError):
                continue
            threading.Thread(target=handler, args=(conn,), daemon=True).start()

    def _serve(self, conn, respond):
        with conn:
            conn.settimeout(0.5)
            while not self.stop.is_set():
                try:
                    data = conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    return
                if not data:
                    return
                conn.sendall(respond(data.decode(errors="ignore").strip()).encode())

    def _dashboard(self, conn):
        self._serve(conn, self.arm.dashboard)

    def _motion(self, conn):
        with self.arm.lock:
            busy = self.arm.motion_client is not None
            if not busy:
                self.arm.motion_client = conn
        if busy:
            conn.close()          # the real controller accepts only one motion client
            return
        try:
            self._serve(conn, self.arm.motion)
        finally:
            with self.arm.lock:
                self.arm.motion_client = None

    def _feedback(self, conn):
        with conn:
            while not self.stop.is_set():
                try:
                    conn.sendall(self.arm.packet())
                except OSError:
                    return
                time.sleep(PERIOD)

    def _simulate(self):
        last = time.monotonic()
        while not self.stop.is_set():
            time.sleep(PERIOD)
            now = time.monotonic()
            self.arm.step(now - last)
            last = now


def start_from_config(config_path, estop_latch_s=0.0):
    with open(config_path, encoding="utf-8") as stream:
        cfg = yaml.safe_load(stream)
    ports = {k: int(v) for k, v in cfg["ports"].items()}
    servers = []
    for name, arm_cfg in cfg["arms"].items():
        arm = SimArm(name, arm_cfg.get("teleop_start_joints", [0, 0, -90, 0, 90, 0]), estop_latch_s)
        servers.append(SimServer(arm, arm_cfg["ip"], ports).start())
    return servers


def default_config():
    from . import robot_config
    path = Path(robot_config.config_path()).with_name("robots_sim.yaml")
    return path


def main():
    parser = argparse.ArgumentParser(description="Fake Nova 2 controllers")
    parser.add_argument("--config", help="robots file (default: robots_sim.yaml)")
    parser.add_argument("--estop-latch", type=float, default=0.0,
                        help="seconds the e-stop alarm stays latched after EmergencyStop")
    args = parser.parse_args()
    config = Path(args.config) if args.config else default_config()
    servers = start_from_config(config, args.estop_latch)
    for server in servers:
        print(f"fake {server.arm.name} arm on {server.ip} (ports {server.ports})")
    print(f"Use:  export NOVA2_ROBOTS={config}")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    for server in servers:
        server.shutdown()


if __name__ == "__main__":
    main()

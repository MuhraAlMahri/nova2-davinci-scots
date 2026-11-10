"""
Fake Nova 2 controllers (nova2_slave_control.fake_robot from the giakhuyendihoc fork, fetched into
third_party/ by scripts/setup_assets.sh): two arms on 127.0.0.2 (right) / 127.0.0.3 (left) with the real
dashboard (29999), motion (30003) and 1440-byte feedback (30004) protocols.

    with FakeControllers(cfg, {"right": q_r, "left": q_l}) as fake:   # starts at these joints (deg), disabled
        robot = HardwareRobot(cfg, ["right", "left"], fake=True)       # enables them, streams ServoJ
"""

import os
import socket
import subprocess
import sys
import time

import yaml

from .config import ROOT

THIRD_PARTY = ROOT / "third_party"
IPS = {"right": "127.0.0.2", "left": "127.0.0.3"}
PORTS = {"dashboard": 29999, "motion": 30003, "feedback": 30004}


def available():
    return (THIRD_PARTY / "nova2_slave_control" / "fake_robot.py").exists()


class FakeControllers:
    def __init__(self, cfg, q_start, workdir=None):
        if not available():
            raise FileNotFoundError("fake Nova 2 controllers not found: run  bash scripts/setup_assets.sh")
        self.workdir = workdir or (ROOT / "results" / "cache" / "fake")
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.robots = self.workdir / "robots_sim.yaml"
        self.robots.write_text(yaml.safe_dump({
            "arms": {a: {"ip": IPS[a], "teleop_start_joints": [float(v) for v in q]} for a, q in q_start.items()},
            "ports": PORTS}))
        self.proc = None

    def __enter__(self):
        for ip in IPS.values():                       # never talk to a leftover controller from an earlier run
            try:
                socket.create_connection((ip, PORTS["dashboard"]), timeout=0.3).close()
            except OSError:
                continue
            self.log = None
            raise RuntimeError(f"something is already listening on {ip}:{PORTS['dashboard']} (a leftover fake controller? "
                               f"pkill -f nova2_slave_control.fake_robot)")
        env = dict(os.environ, PYTHONPATH=str(THIRD_PARTY), PYTHONDONTWRITEBYTECODE="1")   # not ROS's copies
        self.log = open(self.workdir / "fake_robot.log", "w")
        self.proc = subprocess.Popen([sys.executable, "-m", "nova2_slave_control.fake_robot", "--config", str(self.robots)],
                                     cwd=THIRD_PARTY, env=env, stdout=self.log, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + 10.0
        for ip in IPS.values():
            for port in (PORTS["dashboard"], PORTS["feedback"]):     # (the motion port takes one client: not probed)
                while True:
                    try:
                        socket.create_connection((ip, port), timeout=0.5).close()
                        break
                    except OSError:
                        if self.proc.poll() is not None or time.monotonic() > deadline:
                            self.__exit__(None, None, None)
                            raise RuntimeError(f"fake controllers did not start (log: {self.workdir / 'fake_robot.log'})")
                        time.sleep(0.1)
        if self.proc.poll() is not None:              # ours died (e.g. could not bind): the ports answer for someone else
            self.__exit__(None, None, None)
            raise RuntimeError(f"fake controllers exited (log: {self.workdir / 'fake_robot.log'})")
        return self

    def __exit__(self, *exc):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        if getattr(self, "log", None):
            self.log.close()

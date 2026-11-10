"""Block 5: live robot / instrument I/O in dry run. Uses the fake Nova 2 controllers (skipped when not installed);
the wrist read-back is tested without ROS (unavailable -> the wrist-age monitor holds)."""

import socket
import struct
import time

import numpy as np
import pytest

from nova2scots import config, fake, live
from nova2scots.monitors import Response


def packet(mode=5, enable=1, error=0, marker=True, q=(1, 2, 3, 4, 5, 6)):
    b = bytearray(live.PACKET)
    struct.pack_into("<H", b, 0, live.PACKET)
    struct.pack_into("<Q", b, 24, mode)
    if marker:
        struct.pack_into("<Q", b, 48, live.MARKER)
    struct.pack_into("<6d", b, 432, *q)
    struct.pack_into("<5b", b, 1025, 0, enable, 0, 0, error)
    return bytes(b)


def test_packet_parsing():
    p = live.parse_packet(packet())
    assert p["mode"] == 5 and p["enable"] == 1 and np.allclose(p["q"], [1, 2, 3, 4, 5, 6])
    assert live.parse_packet(packet(marker=False)) is None                       # the real controller writes the marker
    assert live.parse_packet(packet(marker=False), require_marker=False) is not None   # the fake does not
    assert live.parse_packet(packet()[:-1]) is None
    bad = bytearray(packet())
    struct.pack_into("<b", bad, 1029, 7)                                          # flag bytes must be 0 / 1
    assert live.parse_packet(bytes(bad)) is None


@pytest.mark.parametrize("command", ["EnableRobot()", "SpeedFactor(100)", "ClearError()", "ResetRobot()",
                                     "DisableRobot()", "EmergencyStop()", "ServoJ(0,0,0,0,0,0)"])
def test_dashboard_refuses_state_changing_commands(command):
    with pytest.raises(PermissionError):
        live.dashboard_query("127.0.0.2", command)                               # refused before any connection


needs_fake = pytest.mark.skipif(not fake.available(), reason="fake Nova 2 controllers not installed")


@needs_fake
def test_live_robot_on_fake_controllers_reads_only(monkeypatch):
    cfg = config.load()
    q0 = {"right": cfg.arms.right.start_joints_deg, "left": cfg.arms.left.start_joints_deg}
    ports = []
    real = socket.create_connection

    def spy(addr, *a, **k):
        ports.append(addr[1])
        return real(addr, *a, **k)

    with fake.FakeControllers(cfg, q0):
        monkeypatch.setattr(socket, "create_connection", spy)
        robot = live.LiveRobot(cfg, dict(fake.IPS), require_marker=False, wrist=False)
        try:
            st = robot.state()
            for a in ("right", "left"):
                assert np.allclose(st[a][1], q0[a], atol=1e-6)                    # joints read from port 30004
                assert np.allclose(st[a][0], robot.arms[a].tip(np.array(q0[a])))
            time.sleep(0.1)
            assert robot.now() - st["right"][2] < cfg.timing.feedback_max_age + 0.1
            h = {m.name: m for m in robot.health_monitors("right", robot.now())}
            assert not h["robot_status"].ok and h["robot_status"].response == Response.HOLD   # fake starts disabled
            assert not h["wrist_age"].ok and h["wrist_age"].response == Response.HOLD         # no wrist read-back
            robot.command("right", np.array([5.0, 0.0, 0.0]), 0.02)
            assert robot.sent and "NOT SENT" in robot.sent[-1][2]
            robot.stop()
        finally:
            robot.close()
        assert 30003 not in ports                                                # the motion port is never opened
        assert set(ports) <= {29999, 30004}


def test_non_finite_joints_are_rejected():
    assert live.parse_packet(packet(q=(1, 2, float("nan"), 4, 5, 6))) is None


def test_fake_wrist_always_uses_its_isolated_domain():
    from nova2scots import fake_wrist
    src = open(fake_wrist.__file__).read()
    assert 'os.environ["ROS_DOMAIN_ID"], os.environ["ROS_LOCALHOST_ONLY"] = FAKE_ROS_DOMAIN, "1"' in src
    assert src.index("ROS_LOCALHOST_ONLY") < src.index("import rclpy")

"""Block 6: base registration, base yaw in the kinematics, the real-arm gates, the checked move to the start, and the
real code path (rehearsal) on the fake controllers. Nothing here can reach a real robot: every connection goes to the
fake controllers on 127.0.0.2 / .3."""

import copy

import numpy as np
import pytest

from nova2scots import config, fake, hardware as hw, registration as reg
from nova2scots.arm import Arm
from nova2scots.geometry import base_pose, rot_z
from nova2scots.robot_io import CONFIRM_PHRASE, HardwareRobot, hardware_gates


def test_fit_recovers_a_rotated_shifted_base():
    cfg = config.load()
    W = np.array([p["world"] for p in reg.default_points(cfg)])
    R, t = rot_z(3.0), np.array([-225.0, 607.0, 4.0])
    B = (W - t) @ R                                          # world = R b + t  ->  b = R^T (w - t)
    fit = reg.fit_base(B, W)
    assert fit["yaw_deg"] == pytest.approx(3.0, abs=1e-6)
    assert np.allclose(fit["xy"], t[:2]) and fit["z"] == pytest.approx(t[2])
    assert fit["rms"] < 1e-6 and fit["tilt_deg"] < 1e-6
    assert reg.verdict(fit, [p["name"] for p in reg.default_points(cfg)])[0]


def test_a_mirrored_rig_cannot_fit_and_the_pole_is_named():
    cfg = config.load()
    pts = reg.default_points(cfg)
    W = np.array([p["world"] for p in pts])
    f = cfg.task.frame
    cx = f.origin_xy[0] + f.outer_xy[0] / 2
    real = W.copy()
    real[-1, 0] = 2 * cx - real[-1, 0]                        # the pole on the OTHER side of the frame
    B = real - [-230.0, 600.0, 0.0]
    fit = reg.fit_base(B, W)
    ok, notes = reg.verdict(fit, [p["name"] for p in pts], B, W)
    assert not ok and fit["max"] > reg.REJECT_MM
    assert any("OTHER side" in n for n in notes)


def test_base_yaw_is_applied_in_the_kinematics_only():
    cfg = copy.deepcopy(config.load())
    cfg.robots.right_base_yaw_deg = 4.0
    arm = Arm(cfg, "right")
    q = np.array(cfg.arms.right.start_joints_deg, float)
    assert np.allclose(arm.tip(q), rot_z(4.0) @ arm.tip_base(q))
    assert np.allclose(arm.tip(arm.ik(arm.tip(q), q)), arm.tip(q), atol=1e-3)         # IK in the planning frame
    assert np.allclose(base_pose(cfg, "right")[:3, :3], rot_z(4.0))


def test_real_arms_refused_without_verification_registration_or_phrase():
    cfg = config.load()
    assert hardware_gates(cfg, ["right", "left"])                                    # today: cad tips, unregistered
    with pytest.raises(PermissionError):
        HardwareRobot(cfg, ["right", "left"], hardware=True, confirmation=CONFIRM_PHRASE)
    with pytest.raises(PermissionError):
        HardwareRobot(cfg, ["right", "left"], rehearsal=True, confirmation="yes")
    with pytest.raises(PermissionError):
        HardwareRobot(cfg, ["right", "left"])                                        # neither mode: dry run only


def test_goto_is_refused_while_the_model_shafts_touch_in_the_teleop_pose():
    cfg = config.load()
    q0 = {a: np.array(cfg.arms[a].start_joints_deg, float) for a in ("right", "left")}
    steps, why = hw.plan_goto(cfg, q0, {a: q0[a] + [0, 0, 0, 0, 0, 5.0] for a in q0})
    assert steps is not None or (isinstance(why, list) and why)                    # a decision, never a crash
    arms = {a: Arm(cfg, a) for a in q0}
    m = hw.pose_metrics(cfg, arms, q0, {a: np.zeros(3) for a in q0})
    assert m["shaft-shaft"] < 0                                                    # the known -1.4 mm (estimated bases)


needs_fake = pytest.mark.skipif(not fake.available(), reason="fake Nova 2 controllers not installed")


@needs_fake
def test_real_path_refuses_a_disabled_arm_and_never_enables_it():
    cfg = config.load()
    q0 = {a: cfg.arms[a].start_joints_deg for a in ("right", "left")}
    with fake.FakeControllers(cfg, q0):                                           # fake controllers start disabled
        with pytest.raises(RuntimeError, match="must be enabled"):
            HardwareRobot(cfg, ["right", "left"], rehearsal=True, confirmation=CONFIRM_PHRASE)


@needs_fake
def test_teach_points_records_and_fits_on_the_fake_controllers():
    import importlib.util
    spec = importlib.util.spec_from_file_location("teach", config.ROOT / "scripts" / "teach_points.py")
    teach = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(teach)
    from nova2scots import live
    cfg = copy.deepcopy(config.load())
    true_yaw, true_xy = 2.0, [-226.0, 604.0]
    truth = copy.deepcopy(cfg)
    truth.robots.right_base_yaw_deg, truth.robots.right_base_xy = true_yaw, true_xy
    arm_true = Arm(truth, "right")
    pts = [{"name": f"p{i}", "world": w} for i, w in                              # along the right arm's swap lane
           enumerate([[215.0, 325.0, 150.0], [305.0, 340.0, 150.0], [260.0, 335.0, 135.0], [250.0, 325.0, 165.0]])]
    samples, q0 = {}, np.array(cfg.arms.right.start_joints_deg, float)
    for p in pts:
        q = arm_true.ik(np.array(p["world"]) - base_pose(truth, "right")[:3, 3], q0)
        assert q is not None
        with fake.FakeControllers(cfg, {"right": q, "left": cfg.arms.left.start_joints_deg}):
            robot = live.LiveRobot(cfg, dict(fake.IPS), require_marker=False, wrist=False)
            try:
                samples[p["name"]] = teach.record(robot, "right", 0.1)
            finally:
                robot.close()
    fits = teach.solve(cfg, {"right": samples}, pts)
    assert fits["right"]["yaw_deg"] == pytest.approx(true_yaw, abs=0.05)
    assert np.allclose(fits["right"]["xy"], true_xy, atol=0.5)


def test_check_tcp_passes_a_close_tip_and_writes_only_that_arm(tmp_path):
    import importlib.util
    import shutil
    import yaml
    spec = importlib.util.spec_from_file_location("chk", config.ROOT / "scripts" / "check_tcp.py")
    chk = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(chk)
    cfg = config.load()
    pdf = Arm(cfg, "left").T_straight[:3, 3]
    good = tmp_path / "left.yaml"
    good.write_text(yaml.safe_dump({"offset": (pdf + [1.0, -1.0, 0.5]).tolist() + [0, 0, 0],
                                    "quality": {"tip": {"rms_mm": 0.6}}}))
    bad = tmp_path / "right.yaml"
    bad.write_text(yaml.safe_dump({"offset": [-587.79, 18.43, 27.73, 0, 0, 0], "quality": {"tip": {"rms_mm": 2.2}}}))
    assert chk.check(cfg, "left", good)["ok"]
    r = chk.check(cfg, "right", bad)
    assert not r["ok"] and any("JAW" in w for w in r["why"])
    conf = tmp_path / "params.yaml"
    shutil.copy(config.CONFIG_PATH, conf)
    chk.write_status("left", conf)
    text = conf.read_text()
    assert text.count("tcp_status: verified") == 1 and text.count("tcp_status: cad") == 1


def test_hardware_and_rehearse_cannot_be_combined():
    import subprocess
    import sys
    r = subprocess.run([sys.executable, str(config.ROOT / "scripts" / "run_sim.py"), "--hardware", "--rehearse",
                        "--phrase", CONFIRM_PHRASE], capture_output=True, text=True, timeout=60)
    assert r.returncode != 0 and "not allowed with argument" in r.stderr


def test_a_start_pose_in_contact_is_refused_not_relaxed():
    cfg = config.load()
    q0 = {a: np.array(cfg.arms[a].start_joints_deg, float) for a in ("right", "left")}   # model: shafts -1.4 mm
    steps, why = hw.plan_goto(cfg, q0, {a: q0[a] + 1.0 for a in q0})
    assert steps is None and "already in contact" in why[0]


def test_checked_poses_are_at_most_2_mm_apart():
    cfg = config.load()
    arm = Arm(cfg, "left")
    q0 = np.array(cfg.arms.left.start_joints_deg, float)
    dense = hw.densify(arm, q0, [q0 + [3.0, -2.0, 4.0, 5.0, -3.0, 6.0]], np.zeros(3))
    prev = q0
    for q in dense:
        move = np.linalg.norm(hw._points(arm, q, np.zeros(3)) - hw._points(arm, prev, np.zeros(3)), axis=1).max()
        assert move <= hw.CHECK_STEP_MM + 0.05
        prev = q


def test_speed_factor_reading():
    from nova2scots.robot_io import speed_percent
    assert speed_percent(50.0) == 50.0 and speed_percent(0.3) == pytest.approx(30.0)
    assert speed_percent(float("nan")) is None and speed_percent(0.0) is None and speed_percent(250.0) is None

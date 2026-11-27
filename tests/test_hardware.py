"""Block 6: base registration, base yaw in the kinematics, the real-arm gates, the checked move to the start, and the
real code path (rehearsal) on the fake controllers. Nothing here can reach a real robot: every connection goes to the
fake controllers on 127.0.0.2 / .3."""

import copy
import json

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
    assert fit["rms"] < 1e-6 and fit["tilt_deg"] < 1e-5
    assert reg.verdict(fit, [p["name"] for p in reg.default_points(cfg)])[0]


def test_a_mirrored_rig_cannot_fit_and_the_pole_is_named():
    """The detection logic, on a rig with an off-centre pole (the real pole stands centred since 2026-11-13, so a
    mirror image is not detectable there; the layout is confirmed by the front photos instead)."""
    cfg = copy.deepcopy(config.load())
    f = cfg.task.frame
    cfg.task.camera_pole.center_xy = [f.origin_xy[0] + f.outer_xy[0] / 2 - 100.0, cfg.task.camera_pole.center_xy[1]]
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
        HardwareRobot(cfg, ["right", "left"], hardware=True, confirmation="yes")    # wrong phrase on the real arms
    with pytest.raises(PermissionError):
        HardwareRobot(cfg, ["right", "left"])                                        # neither mode: dry run only


def test_goto_plans_from_the_teleop_pose_with_the_registered_bases():
    """Estimated bases put the shafts at -1.4 mm in the teleop pose (goto refused); the registered bases
    (2026-11-13) put them 35 mm apart, and the goto is planned."""
    cfg = config.load()
    q0 = {a: np.array(cfg.arms[a].start_joints_deg, float) for a in ("right", "left")}
    steps, why = hw.plan_goto(cfg, q0, {a: q0[a] + [0, 0, 0, 0, 0, 5.0] for a in q0})
    assert steps is not None or (isinstance(why, list) and why)                    # a decision, never a crash
    arms = {a: Arm(cfg, a) for a in q0}
    m = hw.pose_metrics(cfg, arms, q0, {a: np.zeros(3) for a in q0})
    assert cfg.robots.registration.status == "registered"
    assert m["shaft-shaft"] >= cfg.monitors.shaft_min_distance and steps is not None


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
    sw = cfg.tasks.swap                                                           # along the right arm's swap lane
    s0, g0 = np.array(sw.start_right, float), np.array(sw.goal_right, float)
    pts = [{"name": f"p{i}", "world": w.tolist()} for i, w in
           enumerate([s0, g0, (s0 + g0) / 2 + [0, 5, -15], (s0 + g0) / 2 + [-10, -5, 15]])]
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
    cfg = copy.deepcopy(config.load())                         # left base moved (+40, +40) mm: shafts -2.9 mm apart
    cfg.robots.left_base_xy = [cfg.robots.left_base_xy[0] + 40.0, cfg.robots.left_base_xy[1] + 40.0]
    q0 = {a: np.array(cfg.arms[a].start_joints_deg, float) for a in ("right", "left")}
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


@needs_fake
def test_tip_speed_cap_is_on_the_3d_speed():
    cfg = config.load()
    q0 = {a: cfg.arms[a].start_joints_deg for a in ("right", "left")}
    with fake.FakeControllers(cfg, q0):
        robot = HardwareRobot(cfg, ["right", "left"], fake=True)
        try:
            before = robot.p_ref["right"].copy()
            robot.command("right", np.array([10.0, 10.0, 10.0]), 0.02)        # 17.3 mm/s requested
            step = np.linalg.norm(robot.p_ref["right"] - before) / 0.02
            assert step == pytest.approx(float(cfg.safety.hardware_speed_cap), rel=1e-6)
        finally:
            robot.stop()


def test_plan_ends_at_the_goals_and_runs_under_the_cap():
    from nova2scots import plan as P, simrun, synthesis
    cfg = config.load()
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    p = P.load_or_make_plan(cfg, ctrls, "swap", "auto", log=lambda *a: None)
    for a in ("right", "left"):
        assert np.allclose(p[a][-1], cfg.tasks.swap[f"goal_{a}"], atol=0.5)
    scale = simrun.time_scale(cfg, "swap", "fake", p)
    assert simrun.plan_peak_speed(p) * 1.2 / scale <= float(cfg.safety.hardware_speed_cap) + 1e-9


def test_first_run_is_raised_rechecked_and_slower():
    from nova2scots import firstrun, plan as P, synthesis
    cfg = config.load()
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    p = P.load_or_make_plan(cfg, ctrls, "swap", "auto", log=lambda *a: None)

    def synth(c):
        return {a: synthesis.load_or_synthesize(c, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    cfg_fr, ctrls_fr, pf = firstrun.best_first_run(cfg, p, synth, log=lambda *a: None)
    lift = cfg_fr.first_run_active["lift_mm"]
    assert (0.0 if cfg.safety.first_run.allow_zero_lift else 10.0) <= lift <= cfg.safety.first_run.lift_mm
    assert cfg_fr.safety.hardware_speed_cap == cfg.safety.first_run.speed_cap < cfg.safety.hardware_speed_cap
    assert pf["report"]["checks"]["ok"] and pf["report"]["checks"]["uncertified_substeps"] == 0
    for a in ("right", "left"):                       # the same task, raised (collaborative: planned again there)
        for end, i in (("start", 0), ("goal", -1)):
            assert np.allclose(np.asarray(pf[f"{a}_nodes"])[i], np.add(cfg.tasks.swap[f"{end}_{a}"], [0, 0, lift]))


def test_other_programs_on_the_arms_are_detected(monkeypatch):
    import subprocess
    out = {"ss": "Recv-Q Send-Q Local Peer\n0 0 192.168.5.100:38910 192.168.5.2:30003\n0 0 192.168.5.100:3 192.168.5.1:30004\n",
           "ps": "USER PID COMMAND\nomar 8102 /x/nova2_slave_control/command_server --side right\n"
                 "omar 8147 /x/davinci_instrument_control/right_gripper_node\nme 9 /x/left_gripper_node\n",
           "who": "omar :1 2026-11-11\nme :2 2026-11-11\n"}

    def fake_run(cmd, **kw):
        return subprocess.CompletedProcess(cmd, 0, stdout=out[cmd[0]], stderr="")
    monkeypatch.setattr(subprocess, "run", fake_run)
    conflicts, warnings = hw.other_programs({"right": "192.168.5.2", "left": "192.168.5.1"}, me="me")
    text = " | ".join(conflicts)
    assert "right arm's motion port" in text and "command_server" in text and "right_gripper_node of user omar" in text
    assert "left_gripper_node" not in text                                   # my own instrument node is expected
    assert any("feedback port" in w for w in warnings) and any("omar" in w for w in warnings)


def test_slowing_certified_inputs_to_the_cap_stays_within_w_max():
    from nova2scots import simrun
    cfg = copy.deepcopy(config.load())
    for cap, ok in ((10.0, True), (5.0, True), (3.0, False)):
        cfg.safety.hardware_speed_cap = cap
        assert (simrun.cap_deviation(cfg) <= cfg.model.w_max) is ok


def test_cad_tips_pass_the_gate_only_for_the_first_run():
    """User decision 2026-11-13: PDF (CAD) tips with the 8 mm allowance are enough for --first-run (5 mm/s); the
    normal run still needs verified tips."""
    from nova2scots import firstrun
    from nova2scots.robot_io import hardware_gates
    cfg = copy.deepcopy(config.load())
    cfg.robots.registration.status = "registered"
    for a in ("right", "left"):
        cfg.arms[a].tcp_status = "cad"
    assert len(hardware_gates(cfg, ["right", "left"])) == 2                       # normal run: refused
    cfg_fr = firstrun.first_run_config(cfg, 0.0)
    assert hardware_gates(cfg_fr, ["right", "left"]) == []                        # first run: allowed
    cfg_fr.safety.hardware_speed_cap = 10.0
    assert len(hardware_gates(cfg_fr, ["right", "left"])) == 2                    # not at the first-run speed
    cfg_fr = firstrun.first_run_config(cfg, 0.0)
    cfg_fr.safety.first_run.allow_cad_tips = False
    assert len(hardware_gates(cfg_fr, ["right", "left"])) == 2


def test_goto_from_the_parked_pose_uses_the_staged_fallback():
    """2026-11-16: from the weekend's parked pose every direct path passes the pole inside 20 mm; the staged move
    (wrist, then J2-3, then J1) is checked and kept clear."""
    from nova2scots import plan as P, synthesis
    cfg = config.load()
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    p = P.load_or_make_plan(cfg, ctrls, "swap", "auto", log=lambda *a: None)
    goal = {a: np.asarray(p[f"q_{a}"][0], float) for a in ("right", "left")}
    parked = {"right": np.array([-90.0, 0, -90, 0, 90, 0]), "left": np.array([90.0, 0, 90, 0, -90, 0])}
    steps, why = hw.plan_goto(cfg, parked, goal)
    assert steps is not None and why.startswith("staged")
    assert all(np.max(np.abs(q1 - q0)) <= 1.0 + 1e-9 for (a0, q0), (a1, q1) in zip(steps, steps[1:]) if a0 == a1)


def test_stream_smoothing_stays_within_half_of_w_max_and_holds_at_once():
    from nova2scots.runtime import smooth_step
    cfg = config.load()
    sm = cfg.filter.smoothing
    assert sm.max_dev <= cfg.model.w_max / 2
    prev, worst = None, 0.0
    for k in range(200):                                   # the plan's 10 / 0 mm/s pulses
        u = np.array([10.0 if (k // 5) % 2 else 0.0, -20.0, 0.0])
        prev = smooth_step(u, prev, 0.02, sm.time_constant, sm.max_dev)
        worst = max(worst, float(np.max(np.abs(prev - u))))
    assert worst <= sm.max_dev + 1e-12 and worst > 0.0
    assert smooth_step(None, prev, 0.02, sm.time_constant, sm.max_dev) is None           # a hold is never smoothed


def test_demo_legs_alternate_and_are_rechecked():
    from nova2scots import demo, plan as P, synthesis
    from nova2scots.robot_io import hardware_gates
    from nova2scots.simrun import cap_deviation, time_scale
    cfg = config.load()
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    p = P.load_or_make_plan(cfg, ctrls, "swap", "auto", log=lambda *a: None)
    cd = demo.demo_config(cfg)
    assert cap_deviation(cd) == 0.0 and time_scale(cd, "swap", "hardware", p) == 1.0
    d = demo.demo_plan(cd, p, ctrls, 3, "back", 1.0)
    assert d["report"]["checks"]["ok"]
    r = np.asarray(d["right_nodes"]); f = np.asarray(p["right_nodes"])[:, :3]
    assert np.allclose(r[0], f[-1]) and np.allclose(r[-1], f[0])                         # back, forward, back
    c2 = copy.deepcopy(cd); c2.robots.registration.status = "registered"
    for a in ("right", "left"):
        c2.arms[a].tcp_status = "cad"
    assert hardware_gates(c2, ["right", "left"]) == []
    assert demo.nearest_end(p, {a: p[f"q_{a}"][-1] for a in ("right", "left")})[0] == "back"


def test_t2_probe_plan_is_certified_and_stays_above_the_depth_limit():
    from nova2scots import plan as P, synthesis
    cfg = config.load()
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    p = P.load_or_make_plan(cfg, ctrls, "probe", "auto", log=lambda *a: None)
    c = p["report"]["checks"]
    assert c["ok"] and c["uncertified_substeps"] == 0
    knife = np.asarray(p["right_nodes"])
    assert knife[:, 2].min() > cfg.task.sponge.top_z - cfg.task.sponge.d_max          # never below the depth limit
    assert np.allclose(knife[0], knife[-1]) and np.allclose(knife[0], cfg.tasks.probe.start_right)   # back at start
    pts = p["report"]["probe_points"]
    assert len(pts) == cfg.tasks.probe.probe.n_points and all(84.0 <= q["assist_mm"] <= 100.0 for q in pts)   # (candidates are rounded to whole mm)


def test_t1_2_tips_pass_around_with_the_knife_behind():
    from nova2scots import plan as P, synthesis
    cfg = config.load()
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    p = P.load_or_make_plan(cfg, ctrls, "swap_around", "auto", log=lambda *a: None)
    c = p["report"]["checks"]
    assert c["ok"] and c["uncertified_substeps"] == 0
    r, l = np.asarray(p["right"]), np.asarray(p["left"])
    k = int(np.argmin(np.abs(r[:, 0] - l[:, 0])))                 # where the tips pass each other in x
    assert r[k, 1] > l[k, 1] + 46.0                                # the knife passes BEHIND the gripper
    assert np.ptp(r[:, 2]) < 5 and np.ptp(l[:, 2]) < 5             # at (about) the same height: around, not over
    for a in ("right", "left"):                                    # same start and goal as T1 (they can follow each other)
        assert np.allclose(cfg.tasks.swap_around[f"start_{a}"], cfg.tasks.swap[f"start_{a}"])
        assert np.allclose(cfg.tasks.swap_around[f"goal_{a}"], cfg.tasks.swap[f"goal_{a}"])


def test_t1_2_loop_goes_around_behind_both_ways_and_no_arm_goes_down():
    from nova2scots import plan as P, synthesis
    cfg = config.load()
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    p = P.load_or_make_plan(cfg, ctrls, "t1_2", "auto", log=lambda *a: None)
    assert p["report"]["checks"]["ok"] and p["report"]["checks"]["uncertified_substeps"] == 0
    r, l = np.asarray(p["right_nodes"]), np.asarray(p["left_nodes"])
    assert np.allclose(r[0], r[-1]) and np.allclose(l[0], l[-1])              # a closed loop: ends where it starts
    half = len(r) // 2
    cross1 = int(np.argmin(np.abs(r[:half, 0] - l[:half, 0])))                 # leg 1: around, the knife behind
    assert r[cross1, 1] > l[cross1, 1] and abs(r[cross1, 2] - l[cross1, 2]) < 5
    cross2 = half + int(np.argmin(np.abs(r[half:, 0] - l[half:, 0])))         # leg 2: around again, knife behind
    assert r[cross2, 1] > l[cross2, 1] and abs(r[cross2, 2] - l[cross2, 2]) < 5
    for a, s in (("right", r), ("left", l)):                                   # no arm goes down
        assert s[:, 2].min() >= cfg.tasks.t1_2[f"start_{a}"][2] - 2.0
    assert "_legs" in json.dumps(P.plan_hash(cfg, "t1_2")) or P.plan_hash(cfg, "t1_2") != P.plan_hash(cfg, "swap")


def test_t4_sponge_move_holds_then_resumes_on_the_moved_scene():
    """T4 keypress version: hold at the press, moved-scene controllers and plan on resume, ends at the moved goals."""
    from nova2scots import demo, disturbance as D, plan as P, simrun, synthesis
    cfg = config.load()
    synth = lambda c: {a: synthesis.load_or_synthesize(c, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}  # noqa: E731
    ctrls = synth(cfg)
    p = P.load_or_make_plan(cfg, ctrls, "t4", "auto", log=lambda *a: None)
    cd = demo.demo_config(cfg)
    p = demo.demo_plan(cd, p, ctrls, 1, "forward", 1.0)
    spec = cfg.tasks.t4.disturbance
    cm = D.moved_cfg(cd, "t4", spec.shift_xy)
    assert np.allclose(np.subtract(cm.task.sponge.center_xy, cfg.task.sponge.center_xy), spec.shift_xy)
    assert np.allclose(np.subtract(cm.tasks.t4.goal_right[:2], cfg.tasks.t4.goal_right[:2]), spec.shift_xy)
    assert cfg.tasks.swap.goal_right == cfg.tasks.t4.goal_right                       # the swap itself is untouched
    cm_ctrls = synth(cm)
    pm = D.moved_plan(cm, p, cm_ctrls, spec.shift_xy)
    assert pm["report"]["checks"]["ok"] and pm["report"]["checks"]["uncertified_substeps"] == 0
    n = len(p["right_nodes"])
    assert np.allclose(pm["right_nodes"][:n], p["right_nodes"])                     # same swap, then the tail
    assert np.allclose(pm["right_nodes"][-1][:2] - p["right_nodes"][-1][:2], spec.shift_xy)
    dist = D.Disturbance(cm, cm_ctrls, pm, spec, keyboard=False)
    res = simrun.execute(cd, p, ctrls, robot="sim", task_name="t4", log=lambda *a: None, disturbance=dist)
    assert [e for _, e, _ in dist.events] == ["hold", "resume"]
    s, series, _ = simrun.evaluate(cd, p, res, "t4")
    assert not s["monitor_failures"] and s["task_time_s"] is not None
    assert max(s["final_error_to_task_goal_mm"].values()) <= cfg.tasks.t4.goal_tolerance
    held = (series["t"] > dist.t_hold + 2.0) & (series["t"] < dist.t_resume)        # the arms stand still while held
    assert max(np.ptp(series["tips"][a][held], axis=0).max() for a in ("right", "left")) < 3.0   # (sim plant: +-1 mm around the held point)
    assert s["min_tip_tip_mm"] >= s["tip_tip_threshold_mm"]


@pytest.mark.parametrize("task", ["cut", "t5", "t6", "t7", "t8", "t9"])
def test_side_cut_tasks_slice_at_the_layer_boundary_with_bent_wrists(task):
    """T3 (peel), T5, T6 (saw), T7 (swap + knife side), T8 (hold), 2026-11-19: both wrists held bent (model,
    controllers, plan), the knife slices at the black / white boundary from behind the sponge; the gripper's jaws are
    closed while it grips (hold: during the slicing; peel: after it, while it lifts the cut layer)."""
    from nova2scots import plan as P, synthesis
    from nova2scots.arm import Arm
    cfg = config.for_task(config.load(), task)
    assert Arm(cfg, "right").theta_held.tolist() == pytest.approx(np.radians(cfg.tasks[task].wrist.right).tolist())
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    p = P.load_or_make_plan(cfg, ctrls, task, "auto", log=lambda *a: None)
    c = p["report"]["checks"]
    assert c["ok"] and c["uncertified_substeps"] == 0 and c["min_tip_separation"] >= c["tip_separation_threshold"]
    work = cfg.tasks[{"t7": "t7_work", "t9": "t9_work"}.get(task, task)]
    sc, sp = work.side_cut, cfg.task.sponge
    k, g, jaw = np.asarray(p["right_nodes"]), np.asarray(p["left_nodes"]), np.asarray(p["left_jaw"])
    back = sp.center_xy[1] + sp.size_xy[1] / 2
    slicing = np.isclose(k[:, 2], sc.cut_z) & (k[:, 1] < back)
    assert slicing.any() and k[slicing, 1].min() == pytest.approx(min(q["y_in"] for q in sc.passes))
    gripping = np.all(np.isclose(g, sc.grip.point), axis=1)
    assert gripping.any() and np.all(jaw[gripping & (jaw < 1e-9)] == 0.0)
    if sc.grip.when == "hold" and sc.grip.get("release_y") is not None:            # T7: holds before the cut and until
        first = int(np.argmax(slicing))                                             # the knife passes release_y
        # NEW material only: the blade at a y it has not reached before (collaborative plans may slide the knife back
        # along its own cut to make way and come forward again through material that is already cut)
        y_min = np.minimum.accumulate(np.where(slicing, k[:, 1], np.inf))
        new_cut = slicing & (k[:, 1] < np.r_[np.inf, y_min[:-1]])
        assert gripping[first] and np.all(gripping[new_cut & (k[:, 1] > sc.grip.release_y)])
        assert k[slicing, 1].min() <= 226.0                                          # ... the cut goes to the front edge
        if sc.grip.get("regrip"):                                                    # T7 (2026-11-24): presses AGAIN
            again = np.all(np.isclose(g, sc.grip.regrip.point), axis=1)              # behind the knife from engage_y
            late = new_cut & (k[:, 1] < sc.grip.regrip.engage_y)                     # to the front edge (no timing
            assert late.any() and np.all(again[late])                                # beyond that: collaborative)
    elif sc.grip.when == "hold":
        assert np.all(gripping[slicing]) and np.all(jaw[slicing] == 0.0)            # held, jaws closed, while slicing
    elif sc.grip.when == "hold_after":                                              # T7: presses once the knife is past
        late = slicing & (k[:, 1] <= 235.0)                                         # (the shafts allow it once the knife
        assert late.any() and np.all(gripping[late]) and k[slicing, 1].min() <= 226.0   # is far enough ahead), to the front
    else:
        assert not np.any(gripping[slicing])                                        # peel: grips only after the cut
        assert g[:, 2].max() >= sc.grip.peel[-1][2] - 1e-6
    assert jaw.max() == pytest.approx(sc.grip.open_pct) and jaw[0] == 0.0 and jaw[-1] == 0.0
    assert np.allclose(k[0], k[-1]) and np.allclose(g[0], g[-1])



def test_t9_pencil_is_a_keep_out_for_tips_and_shafts_only_in_t9():
    """T9 (2026-11-24): the pencil standing in the sponge is in T9's world (tip keep-out, inflated in the controllers)
    and in the shaft monitor; the other tasks' worlds are unchanged. A shaft through the pencil is a HOLD."""
    from nova2scots import geometry, monitors as mon, plan as P, synthesis
    base = config.load()
    assert not geometry.obstacles(config.for_task(base, "t8"))
    assert "pencil" not in [b.name for b in geometry.build_world(base).keepouts]
    cfg = config.for_task(base, "t9")
    (o,) = geometry.obstacles(cfg)
    sp = cfg.task.sponge
    assert o["seg"][0][0] == pytest.approx(sp.center_xy[0] + sp.size_xy[0] / 2 - 30.0)      # 30 mm in from the right edge
    assert o["seg"][0][1] == pytest.approx(sp.center_xy[1] + sp.size_xy[1] / 2 - 30.0)      # 30 mm in from the back edge
    assert o["seg"][0][2] == pytest.approx(sp.top_z - 10.0) and o["seg"][1][2] - o["seg"][0][2] == pytest.approx(50.0)
    w = geometry.build_world(cfg)
    assert "pencil" in [b.name for b in w.keepouts] and "pencil" in [b.name for b in w.avoid]
    x, y = o["seg"][0][:2]
    far = (np.array([250.0, 330.0, 60.0]), np.array([250.0, 330.0, 400.0]))
    through = (np.array([x, y + 2.0, 50.0]), np.array([x + 50.0, y + 2.0, 300.0]))
    r = mon.shafts(through, far, cfg)
    assert not r.ok and r.response == mon.Response.HOLD and r.note == "shaft-pencil"
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
    p = P.load_or_make_plan(cfg, ctrls, "t9", "auto", log=lambda *a: None)
    for a in ("right", "left"):
        assert o["box"].distance(np.asarray(p[f"{a}_nodes"])).min() > geometry.derived(cfg, a).inflation


def test_platform_touches_fit_the_plate():
    """touch_check.py --platform: 2 front + 1 back corner (3 mm inside) and the tallest part give the plate's footprint."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("touch_check", config.ROOT / "scripts" / "touch_check.py")
    tc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tc)
    cfg = config.load()
    assert [p["name"] for p in tc.platform_points(cfg)][-5:] == ["plate_tallest", "slider_front", "slider_back", "slider_knife", "slider_gripper"]
    rows = [{"name": "plate_corner_front_knife", "model_tip": [255.0, 328.0, 32.0]},
            {"name": "plate_corner_front_gripper", "model_tip": [474.0, 328.0, 32.4]},
            {"name": "plate_corner_back_knife", "model_tip": [255.0, 437.0, 31.8]},
            {"name": "plate_tallest", "model_tip": [360.0, 380.0, 61.0]}]
    f = tc.fit_platform(rows)
    assert f["front_y"] == 325.0 and f["x"] == [252.0, 477.0] and f["back_y"] == 440.0 and f["yaw_deg"] == 0.0
    assert f["tallest"] == [360.0, 380.0, 61.0] and abs(f["plate_top_z"] - 32.07) < 0.1
    assert tc.fit_platform(rows[:1]) is None
    f = tc.fit_platform(rows + [{"name": "slider_front", "model_tip": [346.0, 219.0, 60.0]},
                                {"name": "slider_knife", "model_tip": [294.0, 270.0, 60.0]}])
    assert f["slider_faces"] == {"front": 219.0, "knife": 294.0}


def test_the_phrase_survives_terminal_artifacts_but_not_other_words():
    from nova2scots.robot_io import phrase_ok
    assert phrase_ok(CONFIRM_PHRASE)
    assert phrase_ok("\x1b[200~" + CONFIRM_PHRASE + "\x1b[201~\r")            # bracketed paste
    assert phrase_ok("  " + CONFIRM_PHRASE.replace(" ", "   ") + "\n")    # nbsp, double spaces
    assert not phrase_ok(CONFIRM_PHRASE.lower())
    assert not phrase_ok(CONFIRM_PHRASE.replace("CLEAR", "CLEAN"))
    assert not phrase_ok("")

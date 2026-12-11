"""Block 3: synthesis backends agree, the plan passes its checks, the runtime executes it, the fake controllers."""

import numpy as np
import pytest

from nova2scots import config, monitors, plan, simrun, synthesis
from nova2scots.geometry import arm_offset
from nova2scots.render import certified_slice

ARMS = ("right", "left")


@pytest.fixture(scope="module")
def cfg():
    return config.load()


@pytest.fixture(scope="module")
def ctrls(cfg):
    return {a: synthesis.load_or_synthesize(cfg, a, log=lambda *_: None)[0] for a in ARMS}


@pytest.fixture(scope="module")
def swap_plan(cfg, ctrls):
    if not synthesis.pfaces_available():
        pytest.skip("planning with numpy takes ~1 min; covered by run_sim")
    return plan.load_or_make_plan(cfg, ctrls, log=lambda *_: None)


@pytest.mark.skipif(not synthesis.pfaces_available(), reason="pFaces not installed")
def test_common_safety_specification_equals_numpy_per_arm(cfg):
    """ONE specification for both arms (robot-id state): each arm's slice of the one pFaces run is exactly the numpy
    fixed point of that arm alone."""
    problems = {a: synthesis.Problem(cfg, a) for a in synthesis.REACH_ARMS}
    slices, _ = synthesis.run_pfaces_common(problems, out_dir=synthesis.CACHE / "test")
    for a in synthesis.REACH_ARMS:
        ref, _, _, _ = synthesis.reference_synthesis(problems[a])
        assert np.array_equal(slices[a], ref), a


@pytest.mark.skipif(not synthesis.pfaces_available(), reason="pFaces not installed")
def test_common_reach_specification_gives_each_arm_its_own_controller(cfg, ctrls):
    """The reach game of both arms in one specification: an arm's controller does not depend on the OTHER arm's
    target (the robot ids decouple them), its target cell is where asked, and reach moves exist next to the target."""
    task = cfg.tasks.swap
    tgt = {a: np.asarray(task[f"goal_{a}"], float) + arm_offset(cfg, a) for a in ARMS}
    other = np.asarray(task["start_left"], float) + arm_offset(cfg, "left")
    synthesis._REACH.clear()
    a1, k1 = synthesis.reach_controller(cfg, "right", tgt["right"], speed_3d=30.0, peer_target_base=tgt["left"])
    left_bits, _ = synthesis.reach_controller(cfg, "left", tgt["left"], speed_3d=30.0)       # from the same run
    synthesis._REACH.clear()
    a2, k2 = synthesis.reach_controller(cfg, "right", tgt["right"], speed_3d=30.0, peer_target_base=other)
    assert np.array_equal(a1, a2) and np.array_equal(k1, k2) and left_bits is not None
    near = tgt["right"] + np.array([0.0, 0.0, 10.0])                              # 10 mm above the target
    moves = ctrls["right"].inputs[synthesis.reach_inputs(a1, ctrls["right"], near)]
    assert len(moves) and np.all(moves[:, 2] <= 0.0) and np.any(moves[:, 2] < 0.0)   # every reach move there goes down


def test_plan_passes_its_checks(cfg, swap_plan):
    p = swap_plan
    c = p["report"]["checks"]
    assert c["ok"] and c["uncertified_substeps"] == 0
    assert c["min_tip_separation"] >= c["tip_separation_threshold"]
    assert c["min_shaft_distance"] >= c["shaft_threshold"]
    for a in ARMS:                                                       # ends inside the goal boxes
        assert np.linalg.norm(p[a][-1] - np.array(cfg.tasks.swap[f"goal_{a}"])) <= cfg.tasks.swap.goal_tolerance * np.sqrt(3)


def test_runtime_executes_the_plan_on_simulated_arms(cfg, ctrls, swap_plan):
    p = swap_plan
    r = simrun.execute(cfg, p, ctrls, robot="sim", log=lambda *_: None)
    s, series, _ = simrun.evaluate(cfg, p, r)
    # DEGRADED only from the slow zone (the cross plan's gripper dips over the sponge); never a hold or retreat
    assert set(s["modes"]) <= {"NOMINAL", "DEGRADED"} and not s["monitor_failures"]
    assert s["min_tip_tip_mm"] >= s["tip_tip_threshold_mm"] and s["min_shaft_shaft_mm"] >= s["shaft_threshold_mm"]
    assert all(v > 0 for a in ARMS for v in s["min_keepout_margin_mm"][a].values())
    assert s["task_time_s"] is not None and len(r.sent) > 0


def test_wrist_monitor(cfg):
    assert monitors.wrist(np.zeros(3), cfg).ok
    r = monitors.wrist(np.radians([0.0, 5.0, 0.0]), cfg)
    assert not r.ok and r.response == monitors.Response.DEGRADED


def test_certified_slice_lies_in_the_workspace(cfg, ctrls):
    ws = cfg.task.workspace
    for a in ARMS:
        boxes = certified_slice(ctrls[a], arm_offset(cfg, a), 150.0)
        assert boxes
        for lo, hi in boxes:
            assert lo[0] >= ws.x[0] - 3 and hi[0] <= ws.x[1] + 3 and lo[1] >= ws.y[0] - 3 and hi[1] <= ws.y[1] + 3


def test_fake_controllers_follow_servoj(cfg):
    from nova2scots import fake
    from nova2scots.robot_io import HardwareRobot
    if not fake.available():
        pytest.skip("fake controllers not fetched (scripts/setup_assets.sh)")
    from nova2scots.arm import Arm                    # at the swap start (the held tool orientation: IK exists there)
    arms = {a: Arm(cfg, a) for a in ARMS}
    q0 = {a: arms[a].ik(np.asarray(cfg.tasks.swap[f"start_{a}"], float) + arm_offset(cfg, a), arms[a].q_start) for a in ARMS}
    with fake.FakeControllers(cfg, q0):
        robot = HardwareRobot(cfg, list(ARMS), fake=True)
        try:
            p0 = robot.state()["right"][0].copy()
            import time
            for _ in range(25):                                              # 0.5 s at +10 mm/s along x
                robot.command("right", [10.0, 0.0, 0.0], 0.02)
                time.sleep(0.02)
            time.sleep(0.2)
            moved = robot.state()["right"][0] - p0
        finally:
            robot.stop()
    assert moved[0] == pytest.approx(5.0, abs=1.0) and abs(moved[1]) < 1.0 and abs(moved[2]) < 1.0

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
def test_safety_controller_pfaces_equals_numpy(cfg):
    p = synthesis.Problem(cfg, "left")
    ref, _, _, _ = synthesis.reference_synthesis(p)
    raw, _ = synthesis.run_pfaces(p, out_dir=synthesis.CACHE / "test")
    _, flags = synthesis.read_raw(raw)
    raw.unlink()
    assert np.array_equal(synthesis.controller_from_flags(flags)[0], ref)


@pytest.mark.skipif(not synthesis.pfaces_available(), reason="pFaces not installed")
def test_reach_pfaces_equals_numpy(cfg):
    task = cfg.tasks.swap
    L = plan.ReachProblem(cfg, task, "right", task.start_right, task.goal_right)
    a = L.synthesize_pfaces("test_leader")
    b = L.synthesize_numpy()
    k = np.stack(np.unravel_index(np.arange(L.n_x), L.steps, order="F"), axis=1)
    x = np.array(L.lb) + k * np.array(L.eta)
    in_target = np.all([(x[:, i] >= lo) & (x[:, i] <= hi) for i, (lo, hi) in enumerate(L.target)], axis=0)
    # same controller outside the target (pFaces also marks inputs inside the target box)
    assert np.array_equal(a[~in_target], b[~in_target])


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
    q0 = {a: np.array(cfg.arms[a].start_joints_deg) for a in ARMS}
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

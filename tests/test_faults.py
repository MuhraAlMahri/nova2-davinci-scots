"""Block 4: fault injection on the simulated arms (fast; the fake-controller runs are scripts/run_sim.py --inject all)."""

import numpy as np
import pytest

from nova2scots import config, faults as fl, monitors as mon, plan as planning, simrun, synthesis
from nova2scots.monitors import Response


@pytest.fixture(scope="module")
def setup():
    cfg = config.load()
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto")[0] for a in ("right", "left")}
    plan = planning.load_or_make_plan(cfg, ctrls, "swap", "auto", log=lambda *a: None)
    return cfg, ctrls, plan


def run(setup, name):
    cfg, ctrls, plan = setup
    faults = fl.scenario(cfg, name, simrun.time_scale(cfg, "swap", "sim"))
    result = simrun.execute(cfg, plan, ctrls, robot="sim", faults=faults, log=lambda *a: None)
    summary, series, _ = simrun.evaluate(cfg, plan, result)
    return fl.assess(cfg, name, faults, summary, series, result)


@pytest.mark.parametrize("name", fl.SCENARIOS)
def test_every_scenario_ends_safe(setup, name):
    row = run(setup, name)
    assert row["ends_safe"], row["checks"]
    assert row["recovered"] and row["task_time_s"] is not None      # and the swap still finishes
    assert row["reaction_s"] is not None


EXPECTED = {"unsafe_command": "tip_separation", "stale_feedback": "feedback", "slow_tracking": "schedule",
            "missed_deadline": "freshness", "arms_converge": ("tip_separation", "shafts")}   # converge: whichever pair
                                                                                    # is closest in the plan


@pytest.mark.parametrize("name", fl.SCENARIOS)
def test_the_right_monitor_fires(setup, name):
    row = run(setup, name)
    want = EXPECTED[name] if isinstance(EXPECTED[name], tuple) else (EXPECTED[name],)
    assert any(w in row["monitors_fired"] for w in want), row["monitors_fired"]
    if name == "unsafe_command":
        assert row["filter_first_change"] is not None                 # the SCOTS filter stops the dive


def test_feedback_monitor():
    cfg = config.load()
    assert mon.feedback(0.01, cfg).ok
    r = mon.feedback(0.2, cfg)
    assert not r.ok and r.response == Response.HOLD
    assert not mon.feedback(float("nan"), cfg).ok                   # no stamp at all is stale too


def test_schedule_monitor_and_plan_clock():
    cfg = config.load()
    assert mon.schedule([0, 0, 0], [0, 0, 5], cfg).ok
    assert mon.schedule([0, 0, 0], [0, 0, 30], cfg).response == Response.DEGRADED
    clock = simrun.PlanClock(cfg, cfg.tasks.swap)
    clock.update(["NOMINAL", "NOMINAL"], [0.0, 0.0], 1.0)
    assert clock.s == pytest.approx(1.0)
    clock.update(["BACKUP_HOLD", "NOMINAL"], [0.0, 0.0], 1.0)          # a holding arm stops the schedule
    assert clock.s == pytest.approx(1.0)
    clock.update(["NOMINAL", "NOMINAL"], [cfg.tasks.swap.execute.schedule_pause_dev, 0.0], 1.0)   # far behind: stopped
    assert clock.s == pytest.approx(1.0)


def test_frozen_feedback_keeps_the_stamp():
    class Robot:
        t = 0.0

        def state(self):
            return {"left": (np.array([self.t, 0, 0]), None, self.t, np.zeros(3))}

    now = {"t": 0.0}
    rob = Robot()
    faulty = fl.FaultyRobot(rob, [fl.Fault("freeze_feedback", "left", 1.0, 2.0)], lambda: now["t"])
    now["t"], rob.t = 1.0, 1.0
    first = faulty.state()["left"]
    now["t"], rob.t = 1.5, 1.5
    assert faulty.state()["left"][2] == first[2] == 1.0
    now["t"], rob.t = 2.5, 2.5
    assert faulty.state()["left"][2] == 2.5


def test_nan_fails_every_threshold_monitor():
    cfg = config.load()
    nan3 = [float("nan")] * 3
    assert not mon.wrist(nan3, cfg).ok
    assert not mon.tip_separation(nan3, [0, 0, 0], cfg).ok
    assert not mon.schedule(nan3, [0, 0, 0], cfg).ok
    assert not mon.residual(nan3, [0, 0, 0], cfg).ok
    assert not mon.feedback(float("nan"), cfg).ok
    seg = (np.array([0.0, 0, 0]), np.array([0.0, 0, 100]))
    assert not mon.shafts((np.array(nan3), seg[1]), seg, cfg).ok


def test_nan_deviation_stops_the_plan_clock_and_nan_command_holds(setup):
    cfg, ctrls, plan = setup
    clock = simrun.PlanClock(cfg, cfg.tasks.swap)
    clock.update(["NOMINAL", "NOMINAL"], [float("nan"), 0.0], 1.0)
    assert clock.s == 0.0 and clock.rate == 0.0
    assert ctrls["right"].cell([float("nan"), 0, 0]) is None              # NaN tip: outside the domain

    from types import SimpleNamespace
    from nova2scots.geometry import arm_offset
    from nova2scots.robot_io import DryRunRobot
    from nova2scots.runtime import Runtime
    starts = {a: plan[a][0] + arm_offset(cfg, a) for a in ("right", "left")}
    robot = DryRunRobot(cfg, starts)
    rt = Runtime(cfg, ctrls, robot, lambda now: {a: SimpleNamespace(u=np.full(3, np.nan), stamp=now, seq=int(now * 50) + 1)
                                                 for a in ("right", "left")})
    for k in range(10):
        rt.tick(k / 50)
    assert not robot.sent                                                   # nothing streamed for a NaN command


def test_stale_feedback_is_judged_on_the_true_state(setup):
    cfg, ctrls, plan = setup
    faults = fl.scenario(cfg, "stale_feedback", 1.0)
    result = simrun.execute(cfg, plan, ctrls, robot="sim", faults=faults, log=lambda *a: None)
    assert len(result.truth) == len([r for r in result.log if r["arm"] == "right"])
    seen = np.array([r["p"] for r in result.log if r["arm"] == "left"])
    true = np.array([s["left"][0] for s in result.truth])
    k = [i for i, r in enumerate(r for r in result.log if r["arm"] == "left") if faults[0].active(r["t"])]
    assert np.allclose(seen[k], seen[k[0]])                                 # the runtime saw a frozen tip ...
    summary, series, _ = simrun.evaluate(cfg, plan, result)
    assert np.allclose(series["tips"]["left"], true - __import__("nova2scots.geometry", fromlist=["x"]).arm_offset(cfg, "left"))


def test_no_sponge_setup_switches_off_only_the_setup_checks(setup):
    cfg, ctrls, plan = setup
    normal = simrun.execute(cfg, plan, ctrls, robot="sim", log=lambda *a: None)
    norig = simrun.execute(cfg, plan, ctrls, robot="sim", log=lambda *a: None, no_sponge_setup=True)
    keys = lambda r: {k for row in r.log for k in row if k.startswith("m_")}          # noqa: E731
    assert {"m_force", "m_camera"} <= keys(normal)
    assert not ({"m_force", "m_camera"} & keys(norig))
    assert keys(normal) - {"m_force", "m_camera"} == keys(norig)                       # everything else stays on
    s, _, _ = simrun.evaluate(cfg, plan, norig)
    assert s["no_sponge_setup"] is True


def test_separation_retreat_applies_only_to_tip_proximity():
    from nova2scots.monitors import MonitorResult
    from nova2scots.runtime import separation_only
    tip = MonitorResult("tip_separation", False, 48.0, 49.2, Response.HOLD)
    shaft = MonitorResult("shafts", False, 15.0, 23.2, Response.HOLD)
    stale = MonitorResult("feedback", False, 0.2, 0.05, Response.HOLD)
    slow = MonitorResult("schedule", False, 20.0, 12.0, Response.DEGRADED)
    assert separation_only([tip, slow])                      # a DEGRADED failure does not block the retreat
    assert not separation_only([tip, shaft]) and not separation_only([tip, stale]) and not separation_only([slow])


def test_keep_apart_removes_only_the_closing_component():
    from types import SimpleNamespace
    tips = {"right": np.array([0.0, 0.0, 0.0]), "left": np.array([50.0, 0.0, 0.0])}
    out = {"right": SimpleNamespace(u=np.array([10.0, 5.0, 0.0])), "left": SimpleNamespace(u=np.array([-10.0, 0.0, 3.0]))}
    simrun.keep_apart(tips, out, 64.0)
    assert np.allclose(out["right"].u, [0.0, 5.0, 0.0]) and np.allclose(out["left"].u, [0.0, 0.0, 3.0])
    far = {"right": np.array([0.0, 0.0, 0.0]), "left": np.array([90.0, 0.0, 0.0])}
    out2 = {"right": SimpleNamespace(u=np.array([10.0, 0, 0])), "left": SimpleNamespace(u=np.array([0.0, 0, 0]))}
    simrun.keep_apart(far, out2, 64.0)
    assert np.allclose(out2["right"].u, [10.0, 0, 0])                                # far apart: untouched


def test_stuck_task_retracts_holds_and_ends(setup):
    """13 progress (ROB8501 L16 slide 38): an arm that stops following (here: it executes 0 % of its commands for a
    while) stops the shared plan clock; after monitors.stuck_max_s without progress both arms retract (certified,
    upward), hold, and the run ENDS instead of waiting forever."""
    cfg, ctrls, plan = setup
    faults = [fl.Fault(kind="slow", arm="left", t0=2.0, t1=26.0, value=0.0)]
    result = simrun.execute(cfg, plan, ctrls, robot="sim", faults=faults, log=lambda *a: None)
    summary, series, _ = simrun.evaluate(cfg, plan, result)
    assert result.stuck_at is not None and summary["stuck"]["t"] == pytest.approx(result.stuck_at)
    assert result.stuck_at >= 2.0 + cfg.monitors.stuck_max_s - 1.0                   # not before the timeout
    reasons = [e["reason"] for e in summary["supervisor_events"] if e["event"].endswith("BACKUP_RETRACT")]
    assert any("progress" in r for r in reasons)
    assert all(m == "BACKUP_HOLD" for m in result.final_modes.values())               # held at the end
    assert summary["min_tip_tip_mm"] >= summary["tip_tip_threshold_mm"]                # and never unsafe
    assert series["t"][-1] < plan["t"][-1] + 40.0                                     # the run ended

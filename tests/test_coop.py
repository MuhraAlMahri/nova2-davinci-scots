"""Collaborative swap (mode coop, nova2scots/coop.py): joint action pairs, right of way elected, not fixed."""

import copy

import numpy as np
import pytest

from nova2scots import config, coop, plan, simrun, synthesis

ARMS = ("right", "left")


@pytest.fixture(scope="module")
def cfg():
    return config.for_task(config.load(), "swap_coop")


@pytest.fixture(scope="module")
def ctrls(cfg):
    return {a: synthesis.load_or_synthesize(cfg, a, log=lambda *_: None)[0] for a in ARMS}


@pytest.fixture(scope="module")
def coop_plan(cfg, ctrls):
    return plan.load_or_make_plan(cfg, ctrls, "swap_coop", log=lambda *_: None)


def test_coop_plan_passes_its_checks_and_reaches_the_goals(cfg, coop_plan):
    c = coop_plan["report"]["checks"]
    assert c["ok"] and c["uncertified_substeps"] == 0
    for a in ARMS:                                                       # exactly at the goals
        assert np.allclose(coop_plan[a][-1], cfg.tasks.swap_coop[f"goal_{a}"])


def test_coop_is_collaborative(coop_plan):
    r = coop_plan["report"]["coop"]
    assert r["both_moving_s"] >= 0.5 * r["duration_s"]                  # both arms move at the same time
    assert set(r["leaders_elected"]) == set(ARMS)                        # each arm gets right of way once
    assert all(r["leader_s"][a] > 0 for a in ARMS)


def test_right_of_way_goes_to_the_arm_closest_to_its_goal(cfg, ctrls):
    t = copy.deepcopy(cfg.tasks.swap_coop)                               # the gripper starts 30 % along its way
    s, g = np.array(t.start_left), np.array(t.goal_left)
    t["start_left"] = list(np.round(s + 0.3 * (g - s)))
    _, rep = coop.CoopPlanner(cfg, t, ctrls, log=lambda *_: None).plan()
    assert rep["leaders_elected"][0] == "left"                          # not the knife: no fixed leader


def test_coop_runs_through_the_safety_runtime(cfg, ctrls, coop_plan):
    r = simrun.execute(cfg, coop_plan, ctrls, robot="sim", task_name="swap_coop", log=lambda *_: None)
    s, _, _ = simrun.evaluate(cfg, coop_plan, r)
    assert set(s["modes"]) <= {"NOMINAL", "DEGRADED"} and not s["monitor_failures"]
    assert s["min_tip_tip_mm"] >= s["tip_tip_threshold_mm"] and s["min_shaft_shaft_mm"] >= s["shaft_threshold_mm"]

"""Collaborative planning (mode coop, nova2scots/coop.py + routes.py) for every task: joint action pairs, right of way
elected (never a fixed leader), the task's own order by rendezvous only."""

import copy

import numpy as np
import pytest

from nova2scots import config, coop, plan, routes, simrun, synthesis

ARMS = ("right", "left")


def setup(name):
    cfg = config.for_task(config.load(), name)
    return cfg, {a: synthesis.load_or_synthesize(cfg, a, log=lambda *_: None)[0] for a in ARMS}


@pytest.fixture(scope="module")
def swap():
    cfg, ctrls = setup("swap")
    return cfg, ctrls, plan.load_or_make_plan(cfg, ctrls, "swap", log=lambda *_: None)


def test_every_task_is_collaborative():
    cfg = config.load()
    for name, t in cfg.tasks.items():
        assert t.get("mode") in ("coop", "sequence"), name
        for leg in t.get("legs", []):
            assert cfg.tasks[leg["task"]].get("mode") == "coop", (name, leg)


def test_swap_plan_passes_its_checks_and_reaches_the_goals(swap):
    cfg, _, p = swap
    c = p["report"]["checks"]
    assert c["ok"] and c["uncertified_substeps"] == 0
    for a in ARMS:
        assert np.allclose(p[a][-1], cfg.tasks.swap[f"goal_{a}"], atol=0.5)       # (target points are whole millimetres)


def test_swap_is_collaborative(swap):
    r = swap[2]["report"]["coop"]
    assert r["both_moving_s"] >= 0.5 * r["duration_s"]                  # both arms move at the same time
    assert set(r["leaders_elected"]) == set(ARMS)                        # each arm gets right of way
    assert all(r["leader_s"][a] > 0 for a in ARMS)


def test_right_of_way_goes_to_the_arm_closest_to_its_target(swap):
    cfg, ctrls, _ = swap
    t = copy.deepcopy(cfg.tasks.swap)                                    # the gripper starts 30 % along its way
    s, g = np.array(t.start_left), np.array(t.goal_left)
    t["start_left"] = list(np.round(s + 0.3 * (g - s)))
    r, _ = routes.build_routes(cfg, t, ctrls)
    _, rep = coop.CoopPlanner(cfg, t, ctrls, r, log=lambda *_: None).plan()
    assert rep["leaders_elected"][0] == "left"                          # not the knife: no fixed leader


def test_swap_runs_through_the_safety_runtime(swap):
    cfg, ctrls, p = swap
    r = simrun.execute(cfg, p, ctrls, robot="sim", task_name="swap", log=lambda *_: None)
    s, _, _ = simrun.evaluate(cfg, p, r)
    assert set(s["modes"]) <= {"NOMINAL", "DEGRADED"} and not s["monitor_failures"]
    assert s["min_tip_tip_mm"] >= s["tip_tip_threshold_mm"] and s["min_shaft_shaft_mm"] >= s["shaft_threshold_mm"]


@pytest.mark.parametrize("name", ["t5"])
def test_side_cut_keeps_the_task_order(name):
    """The knife slices only while the gripper holds the sponge (rendezvous), and the plan passes plan.check."""
    cfg, ctrls = setup(name)
    paths, rep = plan.plan_task(cfg, name, log=lambda *_: None)
    chk, *_ = plan.check(cfg, paths, ctrls)
    assert chk["ok"]
    grip = np.asarray(cfg.tasks[name].side_cut.grip.point, float)
    sp = cfg.task.sponge
    in_sponge = np.where((paths["right"]["p"][:, 2] <= sp.top_z) &
                         (paths["right"]["p"][:, 1] < sp.center_xy[1] + sp.size_xy[1] / 2 - 1))[0]
    first_cut = in_sponge[0]
    held = np.where(np.all(np.isclose(paths["left"]["p"], grip), axis=1))[0]
    assert len(held) and held[0] <= first_cut                            # holding before the blade enters


def test_every_run_saves_its_ticks(swap, tmp_path):
    """ticks.npz + tracking.png (written for every run, also on the real arms): tip, reference, u_N, u, mode per tick."""
    from nova2scots import playback
    cfg, ctrls, p = swap
    r = simrun.execute(cfg, p, ctrls, robot="sim", task_name="swap", log=lambda *_: None)
    s, series, _ = simrun.evaluate(cfg, p, r)
    playback.save_ticks(series, tmp_path / "ticks.npz")
    playback.plot_tracking(cfg, series, tmp_path / "tracking.png")
    d = np.load(tmp_path / "ticks.npz")
    n = len(d["t"])
    for a in ARMS:
        assert d[f"{a}_p"].shape == (n, 3) and d[f"{a}_ref"].shape == (n, 3) and d[f"{a}_uN"].shape == (n, 3)
        assert np.isclose(d[f"{a}_err"].max(), s["max_deviation_from_plan_mm"][a], atol=0.06)
    assert (tmp_path / "tracking.png").stat().st_size > 0

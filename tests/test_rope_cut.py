"""Task setup rope_cut (task_setups/rope_cut): setups that include others, the solid silicone block, the knife's two
targets and the route; the rcm and rope setups are unchanged."""

import numpy as np
import pytest
import yaml

from nova2scots import config, geometry, routes

SETUP = "task_setups/rope_cut/params_rope_cut.yaml"


@pytest.fixture(scope="module")
def cfg():
    return config.for_task(config.load_setup(SETUP), "rope_cut")


def test_include_lays_the_setups_in_order(cfg):
    assert cfg.rcm.enabled and cfg.rcm.lateral_max == 5.0                 # from the rcm setup
    assert cfg.task.rope_box.wall == 2.0 and cfg.task.rope_box.rope.inset == 9.0   # from the rope setup
    assert cfg.rcm.arms.right.port == [212.7, 239.8, 269.7]               # the setup's own values win
    assert cfg.task.rope_box.rope.end_above == 50.0
    assert "include" not in cfg


def test_setups_without_include_are_unchanged():
    for path in ("task_setups/rcm/params_rcm.yaml", "task_setups/rope/params_rope.yaml"):
        with open(path, encoding="utf-8") as f:
            expect = config._wrap(config.merge(config.load(), yaml.safe_load(f)))
        assert config.load_setup(path) == expect


def test_include_cycle_is_refused(tmp_path):
    (tmp_path / "a.yaml").write_text("include: [b.yaml]\n")
    (tmp_path / "b.yaml").write_text("include: [a.yaml]\n")
    with pytest.raises(ValueError):
        config.load_setup(tmp_path / "a.yaml")


def test_solid_block_is_cut_material_not_keep_outs(cfg):
    assert geometry.rope_box_walls(cfg) == []
    block = geometry.rope_block(cfg)
    rb = cfg.task.rope_box
    assert np.allclose(block.lo[2], rb.z[0]) and np.allclose(block.hi[2], rb.z[1])
    names = {b.name for b in geometry.build_world(cfg, "right").avoid}
    assert not any(n.startswith("box ") or n == "silicone block" for n in names)
    assert geometry.rope_block(config.load_setup("task_setups/rope/params_rope.yaml")) is None


def test_depth_limit_is_the_rope_top(cfg):
    mid = sum(cfg.task.rope_box.z) / 2
    top = mid + cfg.task.rope_box.rope.radius
    assert geometry.build_world(cfg, "right").depth_limit_z == pytest.approx(top)


def test_targets_lie_on_the_rope_between_its_ends(cfg):
    pts = geometry.rope_points(cfg)
    x_knife_end, x_grip_end = pts[0][0], pts[-1][0]
    t1, t2 = (np.asarray(t, float) for t in cfg.tasks.rope_cut.cut.targets)
    r = cfg.task.rope_box.rope.radius
    assert x_knife_end + r < t2[0] < t1[0] < x_grip_end - r           # off the upright ends
    assert t1[1] == t2[1] == pts[2][1]                                # over the rope's line
    assert t1[2] == t2[2] > geometry.build_world(cfg, "right").depth_limit_z
    g = np.asarray(cfg.tasks.rope_cut.grasp.point, float)
    assert np.allclose(g[:2], pts[-1][:2]) and pts[-1][2] - 10.0 < g[2] < pts[-1][2]   # the top of the gripper-side end


def test_route(cfg):
    """2026-12-22 (user): only the target points; the knife sets off for its target 1 while the gripper goes to grasp
    the rope. 2026-12-23 (user): the rope is pulled only once the knife has started the cut: the gripper holds it at
    target 1 until the knife is at its target 1 (one order, no point added)."""
    task = cfg.tasks.rope_cut
    r, info = routes.build_routes(cfg, task, None)
    knife, grip = r["right"][1], r["left"][1]
    k1, k2 = (np.round(np.asarray(t, float)) for t in task.cut.targets)
    g1, g2 = np.round(np.asarray(task.grasp.point, float)), np.round(np.asarray(task.grasp.lift_to, float))
    assert [w.p.tolist() for w in knife] == [k1.tolist(), k2.tolist()] and knife[1].straight
    # (2026-12-31, user: "1") the gripper's points on the way to target 1 (grasp.approach_via), passed through
    via = [np.round(np.asarray(v, float)).tolist() for v in (task.grasp.get("approach_via") or [])]
    assert [w.p.tolist() for w in grip[:len(via)]] == via and all(w.pass_tol > 0 for w in grip[:len(via)])
    grip = grip[len(via):]
    assert [w.p.tolist() for w in grip] == [g1.tolist()] * 2 + [g2.tolist()] * 2   # targets 1 and 2 (actions there)
    assert grip[1].jaw == 0.0 and grip[1].dwell > 0                      # jaws closed at target 1
    assert r["left"][2] == float(task.grasp.open_pct)                    # open from its start
    assert knife[0].mark == "cut_started" and grip[1].after == "cut_started"   # pulled once the cut starts
    assert not any(w.sync for w in knife + grip) and not knife[1].mark and not grip[0].after
    assert not any(w.after for w in knife) and not any(w.mark for w in grip)
    assert all(w.dwell == 0 for w in knife)
    assert info["route"] == "rope_cut"


def test_both_second_legs_at_10_mm_s(cfg):
    """2026-12-23 (user): both arms at 10 mm/s (1 mm per 0.1 s step; was 30); they need not arrive together."""
    r, _ = routes.build_routes(cfg, cfg.tasks.rope_cut, None)
    assert r["right"][1][1].step == r["left"][1][2].step == 0.75          # 7.5 mm/s plan (user 2026-12-24)


def test_gripper_target_2_is_higher_and_toward_the_knife(cfg):
    g1, g2 = (np.asarray(v, float) for v in (cfg.tasks.rope_cut.grasp.point, cfg.tasks.rope_cut.grasp.lift_to))
    assert g2[2] > g1[2] and g2[0] < g1[0]                              # the knife is on the -x side
    assert g2[2] <= cfg.task.workspace.z[1]

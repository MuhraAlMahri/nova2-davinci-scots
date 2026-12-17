"""Task setup rope (task_setups/rope): the box and rope geometry, and that the main config is unchanged."""

import numpy as np
import pytest

from nova2scots import config, geometry

SETUP = "task_setups/rope/params_rope.yaml"


@pytest.fixture(scope="module")
def cfg():
    return config.for_task(config.load_setup(SETUP), "rope_grasp")


def test_main_config_has_no_box():
    base = config.load()
    assert geometry.rope_box_walls(base) == [] and geometry.rope_points(base) == []
    assert all(not b.name.startswith("box ") for b in geometry.platform_boxes(base))


def test_box_walls_are_keep_outs(cfg):
    walls = geometry.rope_box_walls(cfg)
    assert len(walls) == 5
    avoid = {b.name for b in geometry.build_world(cfg, "left").avoid}
    assert {b.name for b in walls} <= avoid


def test_rope_ends_point_up_out_of_the_box(cfg):
    pts = geometry.rope_points(cfg)
    rb = cfg.task.rope_box
    top = rb.z[1]
    assert pts[0][2] > top and pts[-1][2] > top                      # both ends above the open top
    assert np.allclose(pts[0][:2], pts[1][:2]) and np.allclose(pts[-1][:2], pts[-2][:2])   # straight up
    assert pts[2][2] == pts[3][2] == pytest.approx(sum(rb.z) / 2)    # the run at mid-height


def test_grasp_point_is_on_the_gripper_side_end(cfg):
    end = geometry.rope_points(cfg)[-1]
    g = cfg.tasks.rope_grasp.grasp
    p = np.asarray(g.point, float)
    assert np.allclose(p[:2], end[:2])
    assert end[2] - 10.0 < p[2] < end[2]                             # the 10 mm jaws reach over the end
    infl = geometry.build_world(cfg, g.arm).info["inflation"]
    assert p[2] > cfg.task.rope_box.z[1] + infl                     # above the inflated walls

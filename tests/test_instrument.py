"""Block 1: the PDF's flange-to-tip kinematics, tested against the PDF itself."""

import numpy as np
import pytest

from nova2scots import config, instrument as ins


@pytest.fixture(scope="module")
def geo():
    cfg = config.load()
    return {arm: ins.Geometry.from_config(cfg, arm) for arm in ins.ARMS}


def random_angles(n, seed=0):
    return np.random.default_rng(seed).uniform(-np.pi, np.pi, (n, 3))


def test_zero_angle_transforms_eqs_40_41(geo):
    right = np.array([[0, 0, -1, -607.1], [0, 1, 0, 20.68], [1, 0, 0, 31.85], [0, 0, 0, 1]])
    left = np.array([[0, 0, 1, 590.1], [0, -1, 0, -20.68], [1, 0, 0, 31.85], [0, 0, 0, 1]])
    assert np.allclose(ins.flange_to_tip("right", geo["right"]), right, atol=1e-9)
    assert np.allclose(ins.flange_to_tip("left", geo["left"]), left, atol=1e-9)


def test_axial_distances_section_6(geo):
    assert -ins.tip_offset("right", geo["right"])[0] == pytest.approx(571.5 + 9.0 + 26.6)     # 607.1
    assert ins.tip_offset("left", geo["left"])[0] == pytest.approx(571.5 + 9.0 + 9.6)         # 590.1


@pytest.mark.parametrize("arm", ins.ARMS)
def test_product_equals_closed_form_eqs_32_37(geo, arm):
    for theta in random_angles(200, seed=1):
        assert np.allclose(ins.flange_to_tip(arm, geo[arm], theta),
                           ins.flange_to_tip_closed_form(arm, geo[arm], theta), atol=1e-9)


@pytest.mark.parametrize("arm", ins.ARMS)
def test_numeric_tip_positions_eqs_38_39(geo, arm):
    for t1, t2, t3 in random_angles(50, seed=2):
        c1, s1, c2, s2, c3, s3 = np.cos(t1), np.sin(t1), np.cos(t2), np.sin(t2), np.cos(t3), np.sin(t3)
        if arm == "right":
            p = [-571.5 - 9 * c2 - 26.6 * c2 * c3,
                 20.68 - 9 * c1 * s2 + 26.6 * s1 * s3 - 26.6 * c1 * s2 * c3,
                 31.85 + 9 * s1 * s2 + 26.6 * c1 * s3 + 26.6 * s1 * s2 * c3]
        else:
            p = [571.5 + 9 * c2 + 9.6 * c2 * c3,
                 -20.68 + 9 * c1 * s2 - 9.6 * s1 * s3 + 9.6 * c1 * s2 * c3,
                 31.85 + 9 * s1 * s2 + 9.6 * c1 * s3 + 9.6 * s1 * s2 * c3]
        assert np.allclose(ins.tip_offset(arm, geo[arm], (t1, t2, t3)), p, atol=1e-9)


@pytest.mark.parametrize("arm", ins.ARMS)
def test_rotation_is_proper(geo, arm):
    for theta in random_angles(200, seed=3):
        R = ins.flange_to_tip(arm, geo[arm], theta)[:3, :3]
        assert np.allclose(R.T @ R, np.eye(3), atol=1e-12)
        assert np.linalg.det(R) == pytest.approx(1.0, abs=1e-12)


def test_mounts_are_related_by_180_deg_about_flange_z_eq_42(geo):
    Rz180 = np.diag([-1.0, -1.0, 1.0, 1.0])
    g = geo["right"]
    assert np.allclose(ins.T01("left", g), Rz180 @ ins.T01("right", g))
    # "for identical geometric parameters the two complete transforms satisfy the same relation"
    for theta in random_angles(50, seed=4):
        assert np.allclose(ins.flange_to_tip("left", g, theta), Rz180 @ ins.flange_to_tip("right", g, theta), atol=1e-9)


def test_each_joint_rotates_about_its_stated_axis(geo):
    g = geo["right"]
    t = 0.7
    assert np.allclose(ins.T12(t, g)[:3, 2], [0, 0, 1])          # roll about +z1
    assert np.allclose(ins.T23(t, g)[:3, 0], [1, 0, 0])          # pitch about +x2
    assert np.allclose(ins.T34(t, g)[:3, 1], [0, 1, 0])          # yaw about +y3


def test_shaft_direction(geo):
    assert np.allclose(ins.shaft_direction_flange("right", geo["right"]), [1, 0, 0])    # tip -> box: +x0
    assert np.allclose(ins.shaft_direction_flange("left", geo["left"]), [-1, 0, 0])     # tip -> box: -x0

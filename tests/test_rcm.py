"""Task setup task_setups/rcm: the shaft pivots about the skin port; the SCOTS specification keeps its sideways
translation at the port within 5 mm (nova2scots/rcm.py)."""

import numpy as np
import pytest

from nova2scots import config, rcm, synthesis
from nova2scots.controller import config_hash

SETUP = config.ROOT / "task_setups" / "rcm" / "params_rcm.yaml"


@pytest.fixture(scope="module")
def cfg():
    return config.load_setup(SETUP)


@pytest.fixture(scope="module")
def pivots(cfg):
    return {a: rcm.for_arm(cfg, a) for a in synthesis.REACH_ARMS}


def test_main_config_unchanged():
    base = config.load()
    assert not base.get("rcm")
    assert config_hash(base) != config_hash(config.load_setup(SETUP))


@pytest.mark.parametrize("arm", synthesis.REACH_ARMS)
def test_shaft_pivots_about_the_port(pivots, arm):
    """The tool slides in and out and turns about the fixed point; the shaft keeps passing through it."""
    pv = pivots[arm]
    home = pv.port + 60.0 * pv.d0
    q = pv.ik(home, pv.arm_model.q_start)
    assert q is not None
    for step in (20.0 * pv.d0, -20.0 * pv.d0, [15.0, 0, 0], [0, 15.0, 0], [-10.0, 8.0, 5.0]):   # in, out, sideways at the tip
        p = home + np.asarray(step)
        q2 = pv.ik(p, q)
        assert q2 is not None
        assert np.linalg.norm(pv.arm_model.tip(q2) - p) < 0.01
        assert np.linalg.norm(pv.lateral(q2)) < 0.01                 # mm: no sideways motion at the pivot
    q3 = pv.ik(home, q, lateral=(3.0, -2.0))                         # a commanded offset is what the joints give
    assert np.allclose(pv.lateral(q3), [3.0, -2.0], atol=0.01)


def test_lateral_controller_keeps_5mm(cfg):
    L = rcm.Lateral(cfg)
    allowed, domain, _ = L.synthesize()
    assert domain[L.k + L.n * L.k]                                    # zero offset is certified
    for s in np.array([[a, b] for a in (-1, 1) for b in (-1, 1)], float):
        assert (np.linalg.norm(L.centers[domain] + s * L.eta / 2, axis=1) <= cfg.rcm.lateral_max + 1e-9).all()
    # worst case: from every certified cell, every certified input, every corner of the disturbance -> a certified cell
    for c in np.flatnonzero(domain):
        for u in L.inputs[allowed[c]]:
            for w in np.array([[a, b] for a in (-1, 1) for b in (-1, 1)], float) * L.w_max:
                for corner in np.array([[a, b] for a in (-1, 1) for b in (-1, 1)], float) * (L.eta / 2 - 1e-9):
                    nxt = L.centers[c] + corner + L.delta * (u + w)
                    k = np.floor(nxt / L.eta + 0.5).astype(int) + L.k
                    assert np.all(k >= 0) and np.all(k < L.n) and domain[k[0] + L.n * k[1]]


def test_lateral_specification_for_pfaces(cfg):
    L = rcm.Lateral(cfg)
    assert 'dim = "3"' in L.common_spec("lateral", "lateral.h") and "xx[0] = 1.0e9f" in L.header()


@pytest.mark.slow
def test_tip_controller_uses_pivot_reach(cfg):
    pr = synthesis.Problem(cfg, "right")
    assert any(b.name == "pivot reach" for b in pr.world.avoid)
    assert not any(b.name.startswith("reach ") for b in pr.world.avoid)      # the held-orientation reach boxes are replaced
    _, domain, _, _ = synthesis.reference_synthesis(pr)
    assert domain.any()

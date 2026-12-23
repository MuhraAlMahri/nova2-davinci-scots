"""The relative SCOTS controller of the two arms together (nova2scots/relative.py, coop.pairs: scots): its unsafe set,
its synthesis (fast numpy = the reference fixed point), the pair look-up the planner uses, and the rcm chain it takes
(tools.bodies at rcm.arms.<arm>.nominal)."""

import numpy as np
import pytest

from nova2scots import config, relative, tools
from nova2scots.synthesis import reference_synthesis

SETUP = "task_setups/rope_cut/params_rope_cut.yaml"
COARSE = 10.0                      # mm cells: small enough a grid for the reference fixed point


@pytest.fixture(scope="module")
def cfg():
    return config.for_task(config.load_setup(SETUP), "rope_cut")


@pytest.fixture(scope="module")
def coarse(cfg):
    return relative.RelativeProblem(cfg, tools.threshold(cfg), COARSE)


def test_rcm_chain_through_the_port_matches_the_real_gap_at_nominal(cfg):
    """With rcm.arms.<arm>.nominal the relative chain is the shaft line through the port there: at the two nominal
    tips the relative gap is the real (pivoting-shaft) gap."""
    pr, pl = (np.asarray(cfg.rcm.arms[a].nominal, float) for a in ("right", "left"))
    assert tools.gap_many(cfg, (pr - pl)[None])[0] == pytest.approx(tools.gap(cfg, pr, pl), abs=0.05)
    off, _ = tools.bodies(cfg)
    for a in ("right", "left"):
        u = np.asarray(cfg.rcm.arms[a].nominal, float) - np.asarray(cfg.rcm.arms[a].port, float)
        h = off[a][0] / np.linalg.norm(off[a][0])
        assert h @ (-u / np.linalg.norm(u)) == pytest.approx(1.0, abs=1e-9)      # housing end back along the shaft


def test_safe_cells_are_safe_everywhere_in_the_cell(cfg, coarse):
    """A safe cell's centre gap is >= gap_min + half its diagonal, and the gap is 1-Lipschitz: so its corners are safe."""
    x = coarse.centers().astype(float)
    safe = np.flatnonzero(~coarse.unsafe)
    rng = np.random.default_rng(0)
    pick = rng.choice(safe, 300, replace=False)
    h = COARSE / 2.0
    corners = np.array([[sx, sy, sz] for sx in (-h, h) for sy in (-h, h) for sz in (-h, h)])
    for c in pick:
        assert tools.gap_many(cfg, x[c] + corners).min() >= coarse.gap_min - 1e-6
    assert coarse.unsafe.any() and (~coarse.unsafe).any()


def test_windows_have_no_ties(coarse):
    w = coarse.windows()
    assert len(w) == coarse.usteps[0]
    assert all(a <= b for a, b in w)
    assert w[len(w) // 2][0] < 0 < w[len(w) // 2][1] + 1                    # hold: the window spans the cell


@pytest.mark.slow
def test_fast_numpy_is_the_reference_fixed_point(coarse):
    allowed, dom, _ = relative.numpy_synthesis_full(coarse)
    ref = reference_synthesis(coarse)
    assert np.array_equal(dom, ref[1])
    assert np.array_equal(allowed, ref[0])


def test_pairs_ok_looks_up_u_right_minus_u_left(coarse):
    allowed, dom, _ = relative.numpy_synthesis_full(coarse)
    bits = np.packbits(allowed, axis=1)
    C = relative.RelativeController(coarse.lb, coarse.eta, coarse.steps, coarse.ulb, coarse.ueta, coarse.usteps,
                                    bits, {})
    U = coarse.inputs().astype(float)
    rng = np.random.default_rng(1)
    cells = rng.choice(np.flatnonzero(dom), 20, replace=False)
    e, m = float(coarse.ueta[0]), float(coarse.uub[0]) / 2.0           # each arm's grid step and largest input
    ur = np.array([[e, 0.0, -e], [0.0, 0.0, 0.0], [m, -m, m]])
    ul = np.array([[0.0, 0.0, 0.0], [-e, e, 0.0], [-m, m, -m]])
    for c in cells:
        d = coarse.centers()[c].astype(float) + 0.3                         # anywhere in the cell
        ok = C.pairs_ok(d, ur, ul)
        for i in range(3):
            for j in range(3):
                v = ur[i] - ul[j]
                k = int(np.flatnonzero(np.all(np.abs(U - v) < 1e-6, axis=1))[0])
                assert ok[i, j] == allowed[c, k]
    assert not C.pairs_ok(np.full(3, 1e6), ur, ul).any()                    # off the grid: nothing certified
    assert C.in_domain(coarse.centers()[cells[0]].astype(float))

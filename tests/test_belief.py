"""ROB8501 L17 on the setup: the sponge-pose belief and the touch-scan decision (nova2scots/belief.py)."""

import pytest

from nova2scots import config
from nova2scots.belief import SpongeBelief


@pytest.fixture
def cfg():
    return config.load()


def test_correction_is_the_bayes_update_per_axis(cfg):
    b = SpongeBelief([0.0, 0.0, 30.0], [4.0, 4.0, 4.0]).correct([2.0, None, 26.0], [4.0, 4.0, 4.0])
    assert b.mean == pytest.approx([1.0, 0.0, 28.0])                 # equal variances: the midpoint
    assert b.sigma == pytest.approx([4.0 / 2 ** 0.5, 4.0, 4.0 / 2 ** 0.5])   # variance halves; skipped axis unchanged


def test_a_known_slide_moves_the_mean_and_widens_the_belief(cfg):
    b = SpongeBelief([0.0, 0.0, 30.0], [1.0, 1.0, 1.0]).predict((8.0, 0.0, 0.0), (2.0, 2.0, 0.0))
    assert b.mean == pytest.approx([8.0, 0.0, 30.0]) and b.sigma[0] == pytest.approx(5 ** 0.5)


def test_scan_pays_only_when_the_belief_is_wide(cfg):
    wide = SpongeBelief([0, 0, 30], cfg.belief.sigma_unknown).decide(cfg, "t8")     # tape-measured only
    tight = SpongeBelief([0, 0, 30], cfg.belief.sigma_initial).decide(cfg, "t8")    # after both arms' touches
    assert wide["choice"] == "scan" and wide["value_of_information"] > 0
    assert tight["choice"] == "cut" and tight["value_of_information"] < 0
    assert 0 <= tight["b_aligned"] <= tight["b_aligned_after_scan"] <= 1            # a scan never hurts the belief
    # Q(cut) = (1 - b) R_fail; Q(scan) = c + (1 - b') R_fail (the lecture's doorway, slides 22-23)
    assert wide["Q_cut"] == pytest.approx((1 - wide["b_aligned"]) * cfg.belief.reward_fail, abs=1e-2)   # (b is rounded)
    assert wide["Q_scan"] == pytest.approx(cfg.belief.reward_scan + (1 - wide["b_aligned_after_scan"])
                                           * cfg.belief.reward_fail, abs=1e-2)

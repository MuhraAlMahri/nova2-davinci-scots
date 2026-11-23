#!/usr/bin/env python3
"""
ROB8501 Lecture 17 on our rig: should we touch-scan the sponge before cutting? (nova2scots/belief.py)

    .venv/bin/python scripts/scan_decision.py               # the current belief (results/sponge_belief.json)
    .venv/bin/python scripts/scan_decision.py --what-if     # also: tape-measured only, after a T4 slide, after a scan
    .venv/bin/python scripts/scan_decision.py --moved       # record: the sponge was handled / replaced (unknown move)
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from nova2scots import config  # noqa: E402
from nova2scots.belief import SpongeBelief, describe  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--what-if", action="store_true")
    ap.add_argument("--moved", action="store_true", help="the sponge was handled or replaced without measuring it")
    args = ap.parse_args()
    cfg = config.load()
    b = SpongeBelief.load(cfg)
    if args.moved:
        b.predict(sigma_add=cfg.belief.sigma_unknown, note="handled / replaced, not measured")
        b.save()
    print(f"belief: sponge centre / top at {[round(v, 1) for v in b.mean]} mm, sigma {[round(v, 2) for v in b.sigma]} mm")
    print(describe(b.decide(cfg, "side cut")))
    if args.what_if:
        cases = [("tape measure only (19 Nov)", SpongeBelief(b.mean, [10.0, 10.0, 3.0])),
                 ("after a T4 slide (8 mm by hand)", SpongeBelief(b.mean, b.sigma).predict((8, 0, 0), cfg.belief.sigma_move)),
                 ("after both arms' corner touches", SpongeBelief(b.mean, [10.0, 10.0, 3.0])
                  .correct([0, 0, 0], cfg.belief.sigma_touch).correct([0, 0, 0], cfg.belief.sigma_touch))]
        for name, bb in cases:
            print(f"\n{name}: sigma {[round(v, 2) for v in bb.sigma]} mm")
            print("  " + describe(bb.decide(cfg, "side cut")))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Propose swap targets with reach margin: shift the whole swap pattern (both starts, both goals and the planning band)
over a grid of offsets, plan and check each candidate (the plan cache is not touched), and rank them by how far the
plan can be lifted (what --first-run needs, at least --min-lift) and then by how little they move.

    python scripts/propose_targets.py                      # the current config (bases from config / registration)
    python scripts/propose_targets.py --base-y 465         # what-if: bases at y = 465 mm (not written anywhere)
    python scripts/propose_targets.py --write 1            # apply the ranked candidate #1 to config/params.yaml

After --write: rerun run_sim.py (simulation, --inject all, --first-run) before any hardware run.
"""

import argparse
import json
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import nova2scots  # noqa: E402,F401
from nova2scots import config, reach, synthesis  # noqa: E402
from nova2scots.mjscene import ARMS  # noqa: E402


def synth(c):
    return {a: synthesis.load_or_synthesize(c, a, "auto", log=lambda *x: None)[0] for a in ARMS}


def fmt(v):
    return "[" + ", ".join(f"{x:.1f}" for x in v) + "]"


def write(cand, path=config.CONFIG_PATH):
    text = Path(path).read_text()
    for a in ARMS:
        for k in ("start", "goal"):
            pat = re.compile(rf"^(\s+{k}_{a}:\s*)\[[^\]]*\]", re.M)
            assert pat.search(text), f"{k}_{a} not found"
            text = pat.sub(lambda m: m.group(1) + fmt(cand[f"{k}s"][a]), text, count=1)
    ws = re.compile(r"^(  workspace:[^\n]*\n\s+x:\s*)\[[^\]]*\]", re.M)
    assert ws.search(text), "task.workspace.x not found"
    text = ws.sub(lambda m: m.group(1) + fmt(cand["workspace_x"]), text, count=1)
    for a, t in (("right", -cand["tilt"]), ("left", cand["tilt"])):
        pat = re.compile(rf"^(  {a}:\n(?:    .*\n)*?    tool_tilt_deg:\s*)\[[^\]]*\]", re.M)
        assert pat.search(text), f"arms.{a}.tool_tilt_deg not found"
        text = pat.sub(lambda m: m.group(1) + fmt([0.0, t, 0.0]), text, count=1)
    b = cand["band"]
    pat = re.compile(r"^(\s+band_xy:\s*)\{[^}]*\}", re.M)
    assert pat.search(text), "band_xy not found"
    text = pat.sub(lambda m: m.group(1) + "{x: " + fmt(b["x"]) + ", y: " + fmt(b["y"]) + "}", text, count=1)
    Path(path).write_text(text)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base-y", type=float, help="what-if: evaluate with the bases at this y (mm); never written")
    ap.add_argument("--min-lift", type=float, default=30.0, help="required --first-run lift (mm)")
    ap.add_argument("--tilt", action="store_true",
                    help="also try held tool orientations tilted about the flange y (knife -t, gripper +t; t = 10, 20, 30 deg)")
    ap.add_argument("--write", type=int, metavar="N", help="apply ranked candidate N (1 = best) to the config")
    args = ap.parse_args()
    if args.write and args.base_y is not None:
        raise SystemExit("--write applies to the config's own bases: run without --base-y")
    cfg = config.load()
    print(f"bases: right at {cfg.robots.right_base_xy if args.base_y is None else [cfg.robots.right_base_xy[0], args.base_y]}"
          f" ({cfg.robots.registration.status}); each candidate: plan, full check, lift search up to "
          f"+{reach.LIFT_MAX:g} mm")
    tilts = (0.0, 10.0, 20.0, 30.0) if args.tilt else (0.0,)
    offsets = [(dx, 0.0, dz) for dz in (0.0, 10.0) for dx in (0.0, 20.0, 40.0, 60.0)] if args.tilt else None
    ranked, everything = reach.propose(cfg, synth, base_y=args.base_y, offsets=offsets, tilts=tilts)
    good = [r for r in ranked if r["margin"]["max_lift_mm"] >= args.min_lift]
    lines = [f"# Swap target proposals ({time.strftime('%Y-%m-%d %H:%M')})", "",
             f"Bases: right y = {args.base_y if args.base_y is not None else cfg.robots.right_base_xy[1]} mm"
             f" ({'what-if' if args.base_y is not None else cfg.robots.registration.status}). Required lift: "
             f"+{args.min_lift:g} mm.", "",
             "| # | tilt (knife / gripper) | offset (dx, dy, dz) mm | knife start -> goal | gripper start -> goal | max lift | tips | shafts | reach keep-out (knife / gripper) |",
             "|---|---|---|---|---|---|---|---|---|"]
    for i, r in enumerate(ranked, 1):
        m = r["margin"]
        lines.append(f"| {i}{' ✓' if m['max_lift_mm'] >= args.min_lift else ''} | {-r['tilt']:g} / {r['tilt']:g} deg | "
                     f"({r['dx']:+.0f}, {r['dy']:+.0f}, {r['dz']:+.0f}) | "
                     f"{fmt(r['starts']['right'])} -> {fmt(r['goals']['right'])} | {fmt(r['starts']['left'])} -> "
                     f"{fmt(r['goals']['left'])} | +{m['max_lift_mm']:g} mm | {r['tips_mm']} | {r['shafts_mm']} | "
                     f"{m['reach_keepout_mm']['right']} / {m['reach_keepout_mm']['left']} |")
    failed = [r for r in everything if not r["ok"]]
    if failed:
        lines += ["", f"No safe plan for {len(failed)} candidates (first: tilt {failed[0]['tilt']:g}, offset "
                  f"({failed[0]['dx']:+.0f}, {failed[0]['dy']:+.0f}, {failed[0]['dz']:+.0f}): {failed[0]['why']})."]
    lines += ["", f"{len(good)} of {len(everything)} candidates lift at least +{args.min_lift:g} mm (marked ✓)."]
    text = "\n".join(lines) + "\n"
    out = config.ROOT / "results" / "proposals"
    out.mkdir(parents=True, exist_ok=True)
    name = f"targets_{'base_y_%g' % args.base_y if args.base_y is not None else 'config'}{'_tilt' if args.tilt else ''}.md"
    (out / name).write_text(text)
    (out / name.replace(".md", ".json")).write_text(json.dumps(ranked, default=float, indent=1))
    print("\n" + text + f"(saved: {out / name})")
    if args.write:
        cand = ranked[args.write - 1]
        if cand["margin"]["max_lift_mm"] < args.min_lift:
            raise SystemExit(f"candidate {args.write} lifts only +{cand['margin']['max_lift_mm']:g} mm < {args.min_lift:g}")
        write(cand)
        print(f"written: candidate {args.write} (offset {cand['dx']:+.0f}, {cand['dy']:+.0f}, {cand['dz']:+.0f}) -> "
              "config/params.yaml. "
              "Rerun run_sim.py (nominal, --inject all, --first-run) before any hardware run.")


if __name__ == "__main__":
    main()

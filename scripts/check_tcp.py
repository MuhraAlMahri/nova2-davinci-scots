#!/usr/bin/env python3
"""
Lab-day tip check (Block 6): compare the tip measured with the fork's tool_calibration with this project's PDF tip.

    python scripts/check_tcp.py                         # both arms, from ~/.ros/nova2_tcp/<arm>_tcp.yaml
    python scripts/check_tcp.py --file right=PATH       # another file for an arm
    python scripts/check_tcp.py --write                 # mark the arms that pass: arms.<arm>.tcp_status: verified

An arm passes when the measured tip (flange frame, wrist straight) is within tip_error.verified (3 mm) of the PDF tip
and the calibration's tip fit RMS is <= 1.5 mm. Passing lowers that arm's tip allowance from 8 mm to 3 mm (the
controllers and the plan are recomputed on the next run). Measure the RIGHT arm on the KNIFE tip, the left on the closed
gripper jaws, wrist straight (the fork's gripper node in locked mode).
"""

import argparse
import re
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from nova2scots import config  # noqa: E402
from nova2scots.arm import Arm  # noqa: E402

RMS_MAX = 1.5


def check(cfg, arm, path):
    data = yaml.safe_load(Path(path).read_text())
    measured = np.array(data["offset"][:3], float)
    pdf = Arm(cfg, arm).T_straight[:3, 3]
    d = float(np.linalg.norm(measured - pdf))
    rms = float((data.get("quality") or {}).get("tip", {}).get("rms_mm", np.nan))
    lim = float(cfg.tip_error.verified)
    ok = d <= lim and rms <= RMS_MAX
    why = [] if ok else ([f"{d:.1f} mm from the PDF tip (> {lim:g})"] if d > lim else []) + \
        ([f"tip fit RMS {rms:.2f} mm (> {RMS_MAX:g}, or missing)"] if not rms <= RMS_MAX else [])
    if d > 15.0 and arm == "right":
        why.append("about the knife length off: was the JAW tip touched instead of the knife tip?")
    return {"arm": arm, "file": str(path), "measured": measured.round(2).tolist(), "pdf": pdf.round(2).tolist(),
            "distance_mm": round(d, 2), "rms_mm": rms, "ok": ok, "why": why, "updated": data.get("updated")}


def write_status(arm, path=config.CONFIG_PATH):
    text = Path(path).read_text()
    block = re.search(rf"^  {arm}:\n(?:    .*\n)+", text, re.M)
    if not block:
        raise KeyError(f"arms.{arm} not found")
    new = re.sub(r"^(    tcp_status:\s*)\w+", r"\1verified", block.group(0), count=1, flags=re.M)
    Path(path).write_text(text[:block.start()] + new + text[block.end():])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", action="append", default=[], help="arm=PATH (default ~/.ros/nova2_tcp/<arm>_tcp.yaml)")
    ap.add_argument("--write", action="store_true", help="set tcp_status: verified for the arms that pass")
    args = ap.parse_args()
    cfg = config.load()
    files = {a: Path.home() / ".ros" / "nova2_tcp" / f"{a}_tcp.yaml" for a in ("right", "left")}
    files.update(dict(f.split("=", 1) for f in args.file))
    for arm, path in files.items():
        if not Path(path).exists():
            print(f"{arm}: no calibration file {path} (run the fork's tool_calibration --arm {arm})")
            continue
        r = check(cfg, arm, path)
        print(f"{arm}: measured tip {r['measured']} vs PDF {r['pdf']} (flange frame, mm): {r['distance_mm']} mm apart, "
              f"fit RMS {r['rms_mm']} mm ({r['updated']}) -> {'PASS' if r['ok'] else 'FAIL'}")
        for w in r["why"]:
            print(f"    {w}")
        if r["ok"] and args.write:
            write_status(arm)
            print(f"    written: arms.{arm}.tcp_status: verified (tip allowance 3 mm from the next run)")


if __name__ == "__main__":
    main()

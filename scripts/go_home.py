"""
Move both arms slowly back to the home pose (the teleop start, arms.<arm>.start_joints_deg) along a model-checked path:
the same move as --home-after / --goto-start (nova2scots.hardware.goto_start: <= 5 deg/s per joint, the tip-speed cap,
every pose checked against the keep-outs, the other arm's shaft and the camera), on its own, without running a task.

    .venv/bin/python scripts/go_home.py --check              # read the lab arms (port 30004 only) and check the path; nothing moves
    .venv/bin/python scripts/go_home.py --rehearse           # the same code path on the fake controllers, from the lab arms' pose
    .venv/bin/python scripts/go_home.py --hardware           # THE REAL ARMS (typed confirmation; gripper nodes in wrist_mode full)

A tip that starts in the sponge (e.g. after T5's front grip) first goes straight up --lift mm (default 60).
Real arms: the wrists are first commanded straight (jaws closed), then the arms move; Ctrl+C or the e-stop stops them.
"""

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import nova2scots  # noqa: E402,F401
from nova2scots import config, hardware, simrun  # noqa: E402
from nova2scots.plan import ARMS  # noqa: E402
from nova2scots.robot_io import CONFIRM_PHRASE, hardware_gates, phrase_ok  # noqa: E402


def read_lab_joints(cfg, timeout=3.0):
    from nova2scots import live
    readers = {a: live.ArmReader(a, cfg.arms[a].ip) for a in ARMS}
    try:
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end and any(r.latest is None for r in readers.values()):
            time.sleep(0.05)
        missing = [a for a, r in readers.items() if r.latest is None]
        if missing:
            raise SystemExit(f"no feedback from the lab arms {missing}: are they powered and on the robot network?")
        return {a: np.array(r.latest["q"], float) for a, r in readers.items()}
    finally:
        for r in readers.values():
            r.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--check", action="store_true", help="read the lab arms and check the path in the model only")
    g.add_argument("--rehearse", action="store_true", help="fake controllers + fake wrist, starting at the lab pose")
    g.add_argument("--hardware", action="store_true", help="the REAL arms")
    ap.add_argument("--lift", type=float, default=60.0, metavar="MM",
                    help="a tip that starts in the sponge first goes straight up this far (default 60 mm; 0: refuse)")
    ap.add_argument("--setup", help="the task setup the arms are in (its keep-outs checked too), e.g. "
                                    "scratch_rcm/joint/params_rope_cut_joint.yaml")
    ap.add_argument("--task", help="with --setup: the task (its held wrists)")
    ap.add_argument("--up", type=float, default=0.0, metavar="MM",
                    help="first move BOTH tips straight up this far (checked), then home (when the plain way home "
                         "is refused by a small margin)")
    ap.add_argument("--reverse", metavar="RUN_DIR",
                    help="play that real run's own commands (its servoj_commands.txt) backwards to where the arms stood "
                         "before it, the gripper letting go first, then the checked move home; needs --setup / --task "
                         "of that run and the arms still where it ended, e.g. "
                         "results/hardware/rope_cut_online_20261231-120024")
    args = ap.parse_args()
    if args.reverse and not (args.setup and args.task):
        ap.error("--reverse needs the run's --setup and --task")
    cfg = config.load_setup(args.setup) if args.setup else config.load()
    if args.task:
        cfg = config.for_task(cfg, args.task)
    if args.up > 0:                                     # every arm counts as "low": straight up first (plan_lift_out)
        hardware.GOTO_SPONGE_CLEAR_MM = float("inf")
        args.lift = args.up
    cfg.goto_lift_mm = args.lift
    # the PDF (CAD) tips are allowed under the cautious first-run rule only (safety.first_run.allow_cad_tips, user
    # 2026-11-13): its 5 mm/s tip cap; every keep-out / shaft / registration gate stays on
    fr = cfg.safety.first_run
    cfg.safety.hardware_speed_cap = min(float(cfg.safety.hardware_speed_cap), float(fr.speed_cap))
    cfg.first_run_active = {"lift_mm": 0.0, "speed_cap": float(fr.speed_cap), "home_only": True}
    home = {a: np.asarray(cfg.arms[a].get("home_joints_deg") or cfg.arms[a].start_joints_deg, float) for a in ARMS}   # the raised home
    plan = {f"q_{a}": [home[a]] for a in ARMS}          # the "plan start" of _real_path = the home pose

    lab = read_lab_joints(cfg)
    for a in ARMS:
        print(f"  {a}: now {np.round(lab[a], 1).tolist()} -> home {home[a].tolist()}")
    if args.reverse:
        try:
            ticks, run_start, rinfo = hardware.plan_reverse(cfg, args.reverse, lab)
        except RuntimeError as e:
            raise SystemExit(f"REFUSED (nothing was sent): {e}")
        print(f"  back the way the run came: {rinfo}")
        cfg.replay_ticks = ticks
        grasp = (cfg.tasks[args.task].get("grasp") or {}) if args.task in cfg.tasks else {}
        cfg.replay_open = [grasp["arm"]] if grasp.get("arm") else []
        lab_now, lab = lab, run_start                     # the checked move home starts where the reverse ends
    steps, info = hardware.plan_goto(cfg, lab, home, lift_mm=0.0 if args.reverse else args.lift)
    if steps is None:
        raise SystemExit("REFUSED, no path home is clear in the model (nothing was sent):\n    " + "\n    ".join(info))
    print(f"  path home checked in the model: {info} ({len(steps)} checked poses)")
    if args.check:
        return

    robot = "hardware" if args.hardware else "rehearsal"
    gates = hardware_gates(cfg, list(ARMS))
    if args.hardware and gates:
        raise SystemExit("REFUSED: " + "; ".join(gates))
    procs = []
    if args.rehearse:
        from nova2scots.fake_wrist import FAKE_ROS_DOMAIN
        os.environ["ROS_DOMAIN_ID"], os.environ["ROS_LOCALHOST_ONLY"] = FAKE_ROS_DOMAIN, "1"
        procs.append(subprocess.Popen([sys.executable, "-m", "nova2scots.fake_wrist", "--duration", "600"],
                                      cwd=config.ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT))
        time.sleep(1.0)
        cfg.rehearsal_start = {a: [float(v) for v in (lab_now if args.reverse else lab)[a]] for a in ARMS}
    print("  STOP: hardware e-stop, or Ctrl+C here (the arms stop and hold)")
    phrase = ""
    if args.hardware:
        try:
            import readline  # noqa: F401
        except ImportError:
            pass
        for _ in range(3):
            phrase = input(f'  type "{CONFIRM_PHRASE}" to move the REAL arms home: ')
            if phrase_ok(phrase):
                break
            print("  not the phrase (nothing was sent)")
        else:
            raise SystemExit("STOPPED (nothing was sent): the confirmation phrase was not typed")
    base = fake = wrist = cmd = None
    try:
        # connects with every gate, commands the wrists straight (real arms), then the checked slow move home
        base, fake, wrist, cmd = simrun._real_path(cfg, plan, robot, phrase, True, print)
        print(f"  home reached (tips / shaft ends within {hardware.START_TOL_MM:g} mm)")
    except (RuntimeError, PermissionError, ConnectionError) as e:
        raise SystemExit(f"\nSTOPPED (nothing more is sent; the arms hold): {e}")
    finally:
        if base is not None:
            base.stop()
        if cmd is not None:
            cmd.close()
        if wrist is not None:
            wrist.close()
        if fake:
            fake.__exit__(None, None, None)
        for pr in procs:
            pr.terminate()


if __name__ == "__main__":
    main()

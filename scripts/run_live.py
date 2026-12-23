#!/usr/bin/env python3
"""
Live robot / instrument I/O, DRY RUN (Block 5): read both Nova 2 arms (feedback port 30004 + read-only dashboard
queries) and both instrument wrists (the fork's /instrument/<arm>/joint_states), run the full safety runtime on the live
state (SCOTS filter, all monitors incl. the wrist monitor, predictive gate, supervisor) and LOG the ServoJ commands that
would be sent. Nothing is sent to the robots or the instruments; the motion port 30003 is never opened.

    source /opt/ros/humble/setup.bash                      # for the wrist read-back (rclpy)
    python scripts/run_live.py --robots lab                # the real arms + the fork's instrument nodes (read only)
    python scripts/run_live.py --robots fake --fake-wrist  # fake Nova 2 controllers + a fake wrist publisher
    python scripts/run_live.py --robots fake --fake-wrist --bend left:pitch:10:6:9 --silence right:12:14

On the lab arms: start the fork's instrument nodes as usual (e.g. right_instrument:=knife left_instrument:=locked
holds both wrists straight); this script only listens. Options: --nominal hold (default: command zero, monitors
only) | swap (the would-be commands of the swap plan from the current pose), --duration s.
Outputs: results/live/<time>/ (summary.md, log.csv, would_send.txt).
"""

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import nova2scots  # noqa: E402,F401
from nova2scots import config, plan as planning, synthesis  # noqa: E402
from nova2scots.geometry import arm_offset  # noqa: E402
from nova2scots.mjscene import ARMS  # noqa: E402

SWAP_START_TOL_DEG = 2.0          # --nominal swap only from (near) the swap start joints

from nova2scots.fake_wrist import FAKE_ROS_DOMAIN  # noqa: E402  (fake wrist + this reader: own domain, localhost only)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robots", choices=("lab", "fake"), default="lab")
    ap.add_argument("--fake-wrist", action="store_true", help="start a fake wrist publisher (with --robots fake)")
    ap.add_argument("--bend", action="append", default=[], help="fake wrist: arm:joint:deg:t0:t1")
    ap.add_argument("--silence", action="append", default=[], help="fake wrist: arm:t0:t1 (stops publishing)")
    ap.add_argument("--fake-enable-at", type=float, default=2.0,
                    help="fake robots start disabled (mode 4); the TEST HARNESS enables them at this time (s)")
    ap.add_argument("--nominal", choices=("hold", "swap"), default="hold")
    ap.add_argument("--duration", type=float, default=20.0)
    ap.add_argument("--no-wrist", action="store_true", help="do not read the wrists (the wrist-age monitor then holds)")
    ap.add_argument("--hardware", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args()
    if args.hardware:
        raise SystemExit("Refused: this block is dry run only. Moving the robots is not implemented here.")
    if args.robots == "fake":
        os.environ["ROS_DOMAIN_ID"], os.environ["ROS_LOCALHOST_ONLY"] = FAKE_ROS_DOMAIN, "1"
    from nova2scots import live
    from nova2scots.runtime import Runtime

    cfg = config.load()
    ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto")[0] for a in ARMS}
    plan = planning.load_or_make_plan(cfg, ctrls, "swap", "auto", log=lambda *a: None)
    out = config.ROOT / "results" / "live" / time.strftime("%Y%m%d-%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    print(f"DRY RUN: nothing is sent to the robots or instruments ({args.robots}); outputs in {out}")

    fake = wrist_proc = None
    procs = []
    try:
        if args.robots == "fake":
            from nova2scots.fake import FakeControllers, IPS
            fake = FakeControllers(cfg, {a: plan[f"q_{a}"][0] for a in ARMS}).__enter__()
            ips, require_marker = dict(IPS), False          # the fake writes no 0x0123456789ABCDEF marker
            if args.fake_wrist:
                cmd = [sys.executable, "-m", "nova2scots.fake_wrist", "--arms", *ARMS, "--duration", str(args.duration + 10)]
                cmd += sum([["--bend", b] for b in args.bend], []) + sum([["--silence", s] for s in args.silence], [])
                wrist_proc = subprocess.Popen(cmd, cwd=config.ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
                procs.append(wrist_proc)
        else:
            ips, require_marker = {a: cfg.arms[a].ip for a in ARMS}, True
            from nova2scots import hardware
            conflicts, warnings = hardware.other_programs(ips)
            for m in conflicts + warnings:                 # this dry run only reads; a real run would refuse these
                print(f"  note: {m}")
        robot = live.LiveRobot(cfg, ips, require_marker=require_marker, wrist=not args.no_wrist)
        if robot.wrist is not None and not robot.wrist.available:
            print(f"  wrist read-back unavailable: {robot.wrist.error}")

        # pre-flight: where are the arms vs the swap start?
        st = robot.state()
        for a in ARMS:
            dq = float(np.max(np.abs(st[a][1] - plan[f"q_{a}"][0])))
            print(f"  {a}: joints {np.round(st[a][1], 1).tolist()} (max {dq:.1f} deg from the swap start); "
                  f"mode {robot.readers[a].latest['mode']} ({live.MODES.get(robot.readers[a].latest['mode'], '?')})")

        ops = clock = None
        far = max(float(np.max(np.abs(st[a][1] - plan[f"q_{a}"][0]))) for a in ARMS)
        if args.nominal == "swap" and far > SWAP_START_TOL_DEG:
            print(f"  --nominal swap refused: the arms are up to {far:.1f} deg from the swap start (> {SWAP_START_TOL_DEG:g});"
                  " the plan's separation only holds from its start. Using --nominal hold.")
            args.nominal = "hold"
        if args.nominal == "swap":
            from nova2scots.plan import PlanOperator
            from nova2scots.simrun import PlanClock, time_scale
            ex = cfg.tasks.swap.execute
            t_plan = np.asarray(plan["t"]) * time_scale(cfg, "swap", "fake", plan)   # stretched under the hardware cap
            ops = {a: PlanOperator(t_plan, plan[a], arm_offset(cfg, a), ex.gain,
                                   float(cfg.safety.hardware_speed_cap), ex.settle, lead=cfg.timing.tau) for a in ARMS}
            clock = PlanClock(cfg, cfg.tasks.swap)
        seq = {"n": 0}
        dev = {a: 0.0 for a in ARMS}

        def nominal(now):
            seq["n"] += 1
            states = robot.state()
            res = {}
            for a in ARMS:
                if ops is None:
                    res[a] = SimpleNamespace(u=np.zeros(3), stamp=now, seq=seq["n"])
                else:
                    ref = ops[a].reference(clock.s)[0]
                    dev[a] = float(np.linalg.norm(states[a][0] - ref))
                    res[a] = SimpleNamespace(u=ops[a].command(states[a][0], clock.s, clock.rate), stamp=now, seq=seq["n"], ref=ref)
            return res

        rt = Runtime(cfg, ctrls, robot, nominal, norm_cap=float(cfg.safety.hardware_speed_cap))   # no input over the cap
        rt.simulated_time = False
        import gc
        gc.collect()
        gc.disable()                                   # no collector pauses inside the 50 Hz loop
        hz = cfg.timing.stream_hz
        t0 = time.monotonic()
        enabled = args.robots != "fake"
        next_print = 0.0
        k = k_prev = late = 0
        while True:
            now = k / hz
            if now > args.duration:
                break
            lateness = time.monotonic() - (t0 + now)
            rt.injected_tick_duration = None
            if lateness < 0:
                time.sleep(-lateness)
            elif lateness > 1.0 / hz:                      # a whole tick late: skip ahead (no burst of commands);
                late += 1                                  # the freshness monitor sees it as a missed deadline
                k = int((time.monotonic() - t0) * hz)
                now = k / hz
                rt.injected_tick_duration = max(lateness, rt.last_tick)
            if not enabled and now >= args.fake_enable_at:          # test harness -> FAKE controllers only
                for ip in ips.values():
                    with __import__("socket").create_connection((ip, 29999), timeout=1.0) as s:
                        s.sendall(b"EnableRobot()")
                        s.recv(1024)
                enabled = True
                print(f"  t = {now:4.1f} s  [test harness] fake controllers enabled (on the lab arms: the operator does this)")
            rows = rt.tick(now)                            # (the dashboard is polled in LiveRobot's own thread)
            if clock is not None:
                clock.update([rt.arms[a].supervisor.mode.value for a in ARMS], list(dev.values()), (k - k_prev + 1) / hz)
            k_prev = k + 1
            if now >= next_print:
                next_print = now + 1.0
                parts = []
                for r in rows:
                    a = r["arm"]
                    w = np.degrees(r["theta"])
                    wa = r.get("m_wrist_age", float("nan"))
                    tip = r["p"] - arm_offset(cfg, a)
                    parts.append(f"{a}: {r['mode']:<14s} tip {np.round(tip, 0).astype(int).tolist()} wrist "
                                 f"{np.round(w, 1).tolist()} deg ({'-' if not np.isfinite(wa) else f'{1000 * wa:.0f} ms'})"
                                 + (f" FAIL {r['failed']}" if r["failed"] else ""))
                print(f"  t = {now:4.1f} s  " + " | ".join(parts))
            k += 1
        gc.enable()
        write_outputs(cfg, out, rt, robot, args, late)
    finally:
        import gc as _gc
        _gc.enable()
        for p in procs:
            p.terminate()
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()
        if "robot" in locals():
            robot.close()
        if fake:
            fake.__exit__(None, None, None)


def write_outputs(cfg, out, rt, robot, args, late=0):
    import csv
    keys = ["t", "arm", "mode", "failed", "p", "theta", "u", "m_feedback", "m_wrist", "m_wrist_age", "m_robot_status",
            "m_tip_separation", "m_shafts", "m_domain"]
    with open(out / "log.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(keys)
        for r in rt.log:
            w.writerow([np.round(r[k], 3).tolist() if isinstance(r.get(k), np.ndarray) else r.get(k, "") for k in keys])
    (out / "would_send.txt").write_text("".join(f"{t:.3f} {a} {c}\n" for t, a, c in robot.sent))
    lines = [f"# Live I/O dry run ({time.strftime('%Y-%m-%d %H:%M')})", "",
             f"- Robots: {args.robots} ({', '.join(f'{a} {ip}' for a, ip in robot.ips.items())}); nominal command: {args.nominal}; "
             f"{args.duration:g} s.",
             "- NOTHING was sent to the robots or instruments by the live I/O: the motion port was never opened; its "
             "dashboard use is limited to the read-only queries RobotMode() and GetErrorID() (code allows only "
             f"{', '.join(live_queries())})."
             + (" With --robots fake the TEST HARNESS (not the live I/O) sent EnableRobot() to the FAKE controllers."
                if args.robots == "fake" else ""),
             f"- Late control ticks (skipped ahead, counted as missed deadlines): {late}.",
             f"- Commands that WOULD have been streamed: {sum(1 for s in robot.sent if 'ServoJ' in s[2])} "
             "(would_send.txt).", ""]
    for a in ARMS:
        rd = robot.readers[a]
        wr = robot.wrist
        lines.append(f"- {a}: {rd.packets} feedback packets, {rd.rejected} rejected; wrist messages "
                     f"{wr.messages[a] if wr and wr.available else 0}, calibration "
                     f"{'received' if wr and wr.available and wr.calibration[a] else 'not received'}; dashboard "
                     f"{robot.dashboard[a]}")
    lines += ["", "## Supervisor transitions", ""]
    trs = [(t, a, f, to, why) for a, v in rt.transitions().items() for t, f, to, why in v]
    lines += [f"- t = {t:.2f} s, {a}: {f} -> {to} ({why})" for t, a, f, to, why in sorted(trs)] or ["- none"]
    fails = {}
    for r in rt.log:
        for m in filter(None, r["failed"].split(",")):
            fails.setdefault(f"{r['arm']}: {m}", [r["t"], 0])[1] += 1
    lines += ["", "## Monitor failures", ""]
    lines += [f"- {k}: first at {v[0]:.2f} s, {v[1]} ticks" for k, v in fails.items()] or ["- none"]
    (out / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n" + "\n".join(lines))


def live_queries():
    from nova2scots.live import READ_ONLY_QUERIES
    return READ_ONLY_QUERIES


if __name__ == "__main__":
    main()

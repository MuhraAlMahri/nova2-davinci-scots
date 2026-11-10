#!/usr/bin/env python3
"""
Simulation of both Nova 2 + da Vinci arms doing a task, through the same command path as the real robots.

    python scripts/run_sim.py --task swap              # fake Nova 2 controllers, video, summary, then the viewer
    python scripts/run_sim.py --task swap --no-viewer  # no window (e.g. over ssh)
    python scripts/run_sim.py --task swap --robot sim  # simulated tip plants instead (no fake controllers, fast)

Steps: (1) safety controllers for both arms: loaded from results/cache, or synthesized (pFaces if installed, else
numpy); (2) the two-arm plan: loaded or planned (prioritized space-time reach-avoid) and checked; (3) streamed in
real time through the safety runtime (SCOTS filter, monitors, predictive gate, supervisor) as ServoJ commands to the
fake Nova 2 controllers on 127.0.0.2 / .3 (dry run: no real robot); (4) video, clearance plot and summary in
results/sim/<task>/; (5) replay in the MuMuJoCo viewer. Everything follows config/params.yaml: edit it and rerun.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import nova2scots  # noqa: E402,F401  (OpenGL backend before MuJoCo loads)
from nova2scots import config, fake, plan as planning, simrun, synthesis  # noqa: E402
from nova2scots.mjscene import ARMS, Scene  # noqa: E402


def summary_md(cfg, s, info, out):
    k = s["min_keepout_margin_mm"]
    names = list(k["right"])
    lines = [f"# Simulation: task {info['task']} ({time.strftime('%Y-%m-%d %H:%M')})", "",
             f"- Robot: {s['robot']}; nothing was sent to a real arm.",
             f"- Controllers: {info['controllers']}; plan: {info['plan']}.",
             f"- **Task time: {s['task_time_s']} s** (both tips settled within {simrun.SETTLE_MM:g} mm of the plan's end);"
             f" plan {s['plan_duration_s']} s, run x{s['time_scale']} slower under the "
             f"{cfg.safety.hardware_speed_cap:g} mm/s hardware tip-speed cap.",
             f"- Final error to the plan end: right {s['final_error_to_plan_end_mm']['right']} mm, left "
             f"{s['final_error_to_plan_end_mm']['left']} mm (to the task goal: right "
             f"{s['final_error_to_task_goal_mm']['right']} / left {s['final_error_to_task_goal_mm']['left']} mm; the plan "
             f"ends inside the {s['goal_tolerance_mm']:g} mm goal box).",
             f"- Max deviation from the schedule: right {s['max_deviation_from_plan_mm']['right']} mm, left "
             f"{s['max_deviation_from_plan_mm']['left']} mm.", "",
             "## Clearances (minimum over the run)", "",
             "| between | min (mm) | threshold (mm) |", "|---|---|---|",
             f"| tip - tip | {s['min_tip_tip_mm']} | {s['tip_tip_threshold_mm']:g} |",
             f"| shaft - shaft (surface) | {s['min_shaft_shaft_mm']} | {s['shaft_threshold_mm']:g} |",
             f"| shaft - camera pole | {s['min_shaft_pole_mm']} | {s['shaft_threshold_mm']:g} |",
             f"| shaft - camera | {s['min_shaft_camera_mm']} | {s['shaft_threshold_mm']:g} |", "",
             "Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):", "",
             "| keep-out | right (knife) tip | left (gripper) tip |", "|---|---|---|"]
    lines += [f"| {n} | {k['right'][n]} | {k['left'][n]} |" for n in names]
    lines += ["", "## Monitor and supervisor events", "",
              f"- Modes seen: {', '.join(s['modes'])}.",
              f"- Supervisor transitions: {len(s['supervisor_events'])}" + ("" if not s["supervisor_events"] else ":")]
    lines += [f"  - t = {e['t']} s, {e['arm']}: {e['event']} ({e['reason']})" for e in s["supervisor_events"]]
    lines += [f"- Monitor failures: {len(s['monitor_failures'])}" + ("" if not s["monitor_failures"] else ":")]
    lines += [f"  - {n}: first at t = {v['first_t']} s, {v['ticks']} ticks" for n, v in s["monitor_failures"].items()]
    lines += [f"- SCOTS filter changed {100 * s['filter_modified_fraction']:.1f} % of the nominal commands.",
              f"- ServoJ commands streamed: {s['servoj_commands_streamed']}; late control ticks: {s['late_ticks']}.", "",
              "Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`."]
    (out / "summary.md").write_text("\n".join(lines) + "\n")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", choices=sorted(config.load().tasks), default="swap")
    ap.add_argument("--robot", choices=("fake", "sim"), default="fake",
                    help="fake: fake Nova 2 controllers in real time (default); sim: simulated tip plants")
    ap.add_argument("--backend", choices=("auto", "pfaces", "numpy"), default="auto", help="synthesis backend")
    ap.add_argument("--no-viewer", action="store_true", help="do not open the MuJoCo window at the end")
    ap.add_argument("--no-video", action="store_true")
    args = ap.parse_args()
    cfg = config.load()
    out = config.ROOT / "results" / "sim" / args.task
    out.mkdir(parents=True, exist_ok=True)
    t_all = time.monotonic()

    print("1/5 safety controllers (SCOTS safety, both arms)")
    ctrls, srcs = {}, []
    for a in ARMS:
        ctrls[a], i = synthesis.load_or_synthesize(cfg, a, args.backend)
        srcs.append(f"{a} {i['source']}")
        extra = f", pFaces = numpy: {i['pfaces_equals_numpy']}" if "pfaces_equals_numpy" in i else ""
        print(f"  {a}: {i['source']}, {int(ctrls[a].domain.sum())} certified cells of {len(ctrls[a].domain)}{extra}")

    print("2/5 two-arm plan (prioritized space-time reach-avoid) + checks")
    try:
        p = planning.load_or_make_plan(cfg, ctrls, args.task, args.backend)
    except RuntimeError as error:
        raise SystemExit(f"no safe plan, nothing streamed: {error}")
    c = p["report"]["checks"]
    print(f"  {p['source']}: {c['duration_s']:.1f} s; tips >= {c['min_tip_separation']:.1f} mm, shafts >= "
          f"{c['min_shaft_distance']:.1f} mm, keep-outs >= {c['min_keepout_margin']:.1f} mm, "
          f"{c['uncertified_substeps']} of {c['substeps']} sub-steps uncertified")

    robot = args.robot
    if robot == "fake" and not fake.available():
        print("  fake Nova 2 controllers not installed (bash scripts/setup_assets.sh): using the simulated arms")
        robot = "sim"
    print(f"3/5 execution through the safety runtime ({'fake Nova 2 controllers' if robot == 'fake' else 'simulated arms'}, dry run)")
    result = simrun.execute(cfg, p, ctrls, robot=robot, task_name=args.task)
    summary, series, traj = simrun.evaluate(cfg, p, result, args.task)
    traj["ref"] = {a: p[a] for a in ARMS}
    (out / "servoj_commands.txt").write_text("".join(f"{t:.3f} {a} {cmd}\n" for t, a, cmd in result.sent))

    print("4/5 video, plot, summary")
    from nova2scots import playback
    scene = Scene(cfg)
    playback.plot_clearances(cfg, series, summary, out / "clearances.png")
    if not args.no_video:
        n, secs, size = playback.write_video(cfg, scene, traj, series, summary, ctrls, out / "video.mp4")
        print(f"  video: {n} frames {size[0]}x{size[1]} in {secs:.0f} s -> {out / 'video.mp4'}")
    info = {"task": args.task, "controllers": "; ".join(srcs), "plan": f"{p['source']} ({p['report']['backend']})"}
    (out / "summary.json").write_text(json.dumps(dict(summary, **info), indent=1, default=float))
    print()
    print(summary_md(cfg, summary, info, out))
    print(f"\n(total {time.monotonic() - t_all:.0f} s) outputs in {out}")

    if not args.no_viewer:
        import os
        if os.environ.get("DISPLAY"):
            print("5/5 replay in the MuJoCo viewer (close the window to quit)")
            playback.play_interactive(cfg, scene, traj, series, ctrls)
        else:
            print("5/5 no display: skipped the viewer (open results/sim/<task>/video.mp4)")


if __name__ == "__main__":
    main()

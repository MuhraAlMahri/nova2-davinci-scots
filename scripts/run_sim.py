#!/usr/bin/env python3
"""
Simulation of both Nova 2 + da Vinci arms doing a task, through the same command path as the real robots.

    python scripts/run_sim.py --task swap              # fake Nova 2 controllers, video, summary, then the viewer
    python scripts/run_sim.py --task swap --no-viewer  # no window (e.g. over ssh)
    python scripts/run_sim.py --task swap --robot sim  # simulated tip plants instead (no fake controllers, fast)
    python scripts/run_sim.py --task swap --inject arms_converge   # one fault-injection scenario (config: faults.*)
    python scripts/run_sim.py --task swap --inject all --no-viewer # every scenario + results/sim/fault_table.md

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
from nova2scots import config, fake, faults as fl, plan as planning, simrun, synthesis  # noqa: E402
from nova2scots.mjscene import ARMS, Scene  # noqa: E402


def rcm_lines(s):
    """Task setup rcm: the shaft's sideways offset at each pivot (from the joints), against the specification."""
    r = s.get("rcm")
    if not r:
        return []
    m = r["max_lateral_mm"]
    return [f"- Shaft offset sideways at the pivot (rcm): right {m.get('right', '-')} mm, left {m.get('left', '-')} mm "
            f"at most (specification <= {r['limit_mm']:g} mm).", ""]


def reach_lines(info):
    m = info.get("reach_margin")
    if not m:
        return []
    out = ["## Reach margin of the plan", "",
           f"- Highest lift that still passes every check: **+{m['max_lift_mm']:g} mm** (searched to "
           f"+{m['lift_searched_to_mm']:g} mm in {m['lift_step_mm']:g} mm steps); this is what --first-run can use.",
           f"- Planned tips to the reach keep-outs (no singularity-safe IK there): knife {m['reach_keepout_mm']['right']} mm, "
           f"gripper {m['reach_keepout_mm']['left']} mm."]
    for a, j in m["joints"].items():
        out.append(f"- {a}: min |J3| {j['min_abs_J3_deg']} deg (limit {j['J3_limit_deg']:g}), J5 {j['min_J5_from_singular_deg']} "
                   f"deg from singular (limit {j['J5_limit_deg']:g}), max condition number {j['max_condition']} "
                   f"(limit {j['condition_limit']:g}).")
    return out + [""]


def summary_md(cfg, s, info, out, write=True):
    k = s["min_keepout_margin_mm"]
    names = list(k["right"])
    ob = s.get("obstacle_threshold_mm", s["shaft_threshold_mm"])          # 2026-12-20: obstacles >= 10 mm
    hp = str(s.get("min_housing_pair", ""))
    hb = s["shaft_threshold_mm"] if (hp == "housing-housing" or hp.endswith(" shaft")) else ob
    banner = (["**NO-SPONGE-SETUP RUN: the sponge setup was removed. The setup's sensor checks (load-cell force, camera / sponge "
               "drift) were OFF for this run only; every keep-out and every other monitor stayed on.**", ""]
              if s.get("no_sponge_setup") else [])
    lines = [f"# Simulation: task {info['task']} ({time.strftime('%Y-%m-%d %H:%M')})", ""] + banner + [
             f"- Robot: {s['robot']}" + ("; nothing was sent to a real arm." if "REAL" not in s["robot"] else "."),
             *([f"- **T4 sponge move {s['disturbance']['shift_xy_mm']} mm:** "
                + ", ".join(f"{e['event']} at {e['t']} s (plan clock {e['plan_clock_s']} s)" for e in s['disturbance']['events'])
                + (f"; held {s['disturbance']['hold_s']} s" if s['disturbance']['hold_s'] else ("never signalled" if not s['disturbance']['events'] else "; never resumed"))]
               if s.get("disturbance") else []),
             f"- Controllers: {info['controllers']}; plan: {info['plan']}.",
             f"- **Task time: {s['task_time_s']} s** (both tips settled within {simrun.settle_mm(cfg, info['task']):.1f} mm of the plan's end);"
             f" plan {s['plan_duration_s']} s, run x{s['time_scale']} slower under the "
             f"{cfg.safety.hardware_speed_cap:g} mm/s hardware tip-speed cap.",
             f"- Final error to the plan end: right {s['final_error_to_plan_end_mm']['right']} mm, left "
             f"{s['final_error_to_plan_end_mm']['left']} mm (to the task goal: right "
             f"{s['final_error_to_task_goal_mm']['right']} / left {s['final_error_to_task_goal_mm']['left']} mm; the plan "
             f"ends inside the {s['goal_tolerance_mm']:g} mm goal box).",
             f"- Max deviation from the schedule: right {s['max_deviation_from_plan_mm']['right']} mm, left "
             f"{s['max_deviation_from_plan_mm']['left']} mm.", "",
             ] + rcm_lines(s) + reach_lines(info) + coop_lines(info) + [
             "## Clearances (minimum over the run)", "",
             "| between | min (mm) | threshold (mm) |", "|---|---|---|",
             f"| instruments, nearest surfaces | {s.get('min_tool_gap_mm')} | {s.get('tool_gap_threshold_mm', 0):g} |",
             f"| tip - tip (centres) | {s['min_tip_tip_mm']} | {s['tip_tip_threshold_mm']:g} |",
             f"| shaft - shaft (surface) | {s['min_shaft_shaft_mm']} | {s['shaft_threshold_mm']:g} |",
             f"| shaft - camera pole | {s['min_shaft_pole_mm']} | {ob:g} |",
             f"| shaft - camera | {s['min_shaft_camera_mm']} | {ob:g} |",
             f"| instrument housing, nearest ({s.get('min_housing_pair', '')}) | {s.get('min_housing_mm', 'n/a')} | {hb:g} |",
             ] + ([f"| shaft - obstacle (pencil) | {s['min_shaft_obstacle_mm']} | {ob:g} |"]
                  if "min_shaft_obstacle_mm" in s else []) + [
             f"| {a} arm's own parts ({v['parts'] or 'none close'}, at {v['t']} s; >= {v['cap_mm']:g} shown as {v['cap_mm']:g}) "
             f"| {v['mm']} | {s.get('self_clearance_threshold_mm', 0):g} |" for a, v in s.get("min_self_clearance_mm", {}).items()
             ] + [f"| {a} wrist point to the J1-J2 plane (shoulder singularity) | {v} | {cfg.reach.get('shoulder_min_mm', 0):g} |"
                  for a, v in s.get("min_shoulder_distance_mm", {}).items()] + ["",
             "Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= "
             f"{cfg.monitors.get('obstacle_min_distance', 0.0):g} mm, the depth limit > 0):", "",
             f"| keep-out | right (knife) tip | left ({'nozzle' if cfg.arms.left.get('instrument') == 'suction' else 'gripper'}) tip |",
             "|---|---|---|"]
    lines += [f"| {n} | {k['right'][n]} | {k['left'][n]} |" for n in names]
    lines += ["", "## Monitor and supervisor events", "",
              f"- Modes seen: {', '.join(s['modes'])}.",
              f"- Supervisor transitions: {len(s['supervisor_events'])}" + ("" if not s["supervisor_events"] else ":")]
    lines += [f"  - t = {e['t']} s, {e['arm']}: {e['event']} ({e['reason']})" for e in s["supervisor_events"]]
    lines += [f"- Monitor failures: {len(s['monitor_failures'])}" + ("" if not s["monitor_failures"] else ":")]
    lines += [f"  - {n}: first at t = {v['first_t']} s, {v['ticks']} ticks" for n, v in s["monitor_failures"].items()]
    lines += [f"- SCOTS filter changed {100 * s['filter_modified_fraction']:.1f} % of the nominal commands.",
              f"- ServoJ commands streamed: {s['servoj_commands_streamed']}; late control ticks: {s['late_ticks']}.",
              f"- Controller replies read: {s.get('controller_replies') or '-'}; rejected commands: "
              f"{s.get('controller_rejections') or '-'}.", "",
              "Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`."]
    if write:
        (out / "summary.md").write_text("\n".join(lines) + "\n")
    return "\n".join(lines)


def merge_rows(rows):
    """Keep the rows of earlier --inject runs (results/sim/faults/rows.json) and replace the ones just run."""
    path = config.ROOT / "results" / "sim" / "faults" / "rows.json"
    old = json.loads(path.read_text()) if path.exists() else []
    new = {r["scenario"]: r for r in old}
    new.update({r["scenario"]: r for r in rows})
    return [new[n] for n in fl.SCENARIOS if n in new]


def run_one(cfg, args, p, ctrls, robot, out, info, faults, confirmation="", online=None):
    """Execute (optionally with faults), evaluate, write the plot / video / summary. Returns the fault row, or
    (scene, traj, series) for a nominal run."""
    from nova2scots import playback
    out.mkdir(parents=True, exist_ok=True)
    dist = getattr(args, "disturbance", None)
    result = simrun.execute(cfg, p, ctrls, robot=robot, task_name=args.task, faults=faults, confirmation=confirmation,
                            goto=getattr(args, "goto_start", False), no_sponge_setup=getattr(args, "no_sponge_setup", False),
                            home_after=getattr(args, "home_after", False),
                            start_only=getattr(args, "start_only", False),
                            disturbance=dist, online=online)
    if result is None:                                     # --start-only: nothing was streamed, nothing to evaluate
        return None
    if online is not None:                                 # the moves the online run decided, checked as a plan
        if online.error:
            print(f"  online: the planner stopped: {online.error}")
            for a, xs in dict(result.transitions).items():   # (what the monitors / supervisor did before it stopped)
                for x in list(xs)[:15]:
                    print(f"    {a}: {x}")
        p = online.executed_plan(ctrls)
        result.t_plan, result.ref = np.asarray(p["t"]), {a: np.asarray(p[a]) for a in ARMS}   # (its own moves)
        result.jaw = {a: (np.asarray(p[f"{a}_node_t"], float), p[f"{a}_jaw"]) for a in ARMS if f"{a}_jaw" in p}
        c = p["report"]["checks"]
        info = dict(info, online=p["report"]["online"], coop=p["report"])
        print(f"  online: {p['report']['online']}")
        print(f"  online moves checked: {c['duration_s']:.1f} s; tips >= {c['min_tip_separation']:.1f} mm, shafts >= "
              f"{c['min_shaft_distance']:.1f} mm, {c['uncertified_substeps']} of {c['substeps']} sub-steps uncertified")
        for e in p["report"].get("edge") or []:          # (coop.edge_roll) the knife's sharp edge on each cut
            print(f"  blade edge, cut to {[round(v) for v in e['to']]} (roll {e['roll_deg']:+.0f} deg): "
                  f"cos(sharp edge, move) min {e['min_cos']:+.2f} mean {e['mean_cos']:+.2f}; in the blade plane "
                  f">= {e['in_plane_min']:.2f}")
    summary, series, traj = simrun.evaluate(cfg, p, result, args.task)
    traj["ref"] = dict(result.ref)
    (out / "servoj_commands.txt").write_text("".join(f"{t:.3f} {a} {cmd}\n" for t, a, cmd in result.sent))
    ws = getattr(result, "wrist_sent", None) or []
    if ws:                                               # (real path) the wrist per joint target (the knife's roll)
        (out / "wrist_commands.txt").write_text("".join(f"{t:.3f} {a} " + " ".join(f"{v:.3f}" for v in w) + "\n"
                                                        for t, a, w in ws))
        for a in ARMS:
            W = np.array([w for _, b, w in ws if b == a], float)
            T = np.array([t for t, b, _ in ws if b == a], float)
            if not len(W):
                continue
            fast = 0.0                                   # the fastest roll over any 1 s
            for i in range(len(T)):
                j = int(np.searchsorted(T, T[i] + 1.0))
                if j < len(T):
                    fast = max(fast, float(np.abs(W[i:j + 1, 0] - W[i, 0]).max() / max(T[j] - T[i], 1e-9)))
            print(f"  {a} wrist commands: {len(W)}; roll {W[:, 0].min():+.1f} .. {W[:, 0].max():+.1f} deg, fastest "
                  f"{fast:.1f} deg/s (1 s); pitch / yaw max {np.abs(W[:, 1:]).max():.2f} deg")
    if getattr(result, "feedback", None):                # real / fake controllers: every 8 ms feedback packet
        np.savez_compressed(out / "feedback.npz", **{a: v for a, v in result.feedback.items()})
    print("4/5 video, plot, summary")
    scene = Scene(cfg)
    playback.plot_clearances(cfg, series, summary, out / "clearances.png", faults, traj["mode"])
    playback.save_ticks(series, out / "ticks.npz")                       # every 20 ms tick (also on the real arms)
    playback.plot_tracking(cfg, series, out / "tracking.png")
    if not args.no_video:
        after = None
        if dist is not None and dist.t_resume is not None:
            th, tr = dist.t_hold, dist.t_resume
            after = {"t": (th + tr) / 2, "scene": Scene(dist.cfg), "controllers": dist.controllers, "cfg": dist.cfg,
                     "events": [(th, f"T4 HOLD at {th:.1f} s: sponge move signalled, both arms hold"),
                                ((th + tr) / 2, f"T4: the sponge platform moved {dist.shift_xy} mm (arms holding)"),
                                (tr, f"T4 RESUME at {tr:.1f} s: moved-scene controllers, swap finishes at the moved goals")]}
        n, secs, size = playback.write_video(cfg, scene, traj, series, summary, ctrls, out / "video.mp4", faults=faults,
                                             after=after, task_name=args.task)
        print(f"  video: {n} frames {size[0]}x{size[1]} in {secs:.0f} s -> {out / 'video.mp4'}")
    if faults:
        row = fl.assess(cfg, info["scenario"], faults, summary, series, result)
        (out / "summary.json").write_text(json.dumps(dict(summary, **info, fault=row), indent=1, default=float))
        (out / "summary.md").write_text(fl.fault_table([row]) + "\n" + summary_md(cfg, summary, info, out, write=False))
        return row
    (out / "summary.json").write_text(json.dumps(dict(summary, **info), indent=1, default=float))
    print()
    print(summary_md(cfg, summary, info, out))
    return scene, traj, series


def info_of(args, srcs, p):
    return {"task": args.task, "controllers": "; ".join(srcs), "plan": f"{p['source']} ({p['report']['backend']})",
            "reach_margin": p["report"].get("reach_margin"), "coop": p["report"].get("coop")}


def coop_lines(info):
    r = info.get("coop")
    if not r:
        return []
    names = {"right": "knife (right)", "left": f"{r.get('left_tool', 'gripper')} (left)"}
    rel = r.get("relative")
    row = "when stuck or a conflict is predicted" if r.get("elect_on_conflict") else "only when stuck"
    head = (f"## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way {row})"
            if rel else "## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)")
    out = [head, "",
           f"- Plan {r['duration_s']} s, both arms moving {r['both_moving_s']} s; right of way held: "
           + ", ".join(f"{names[a]} {v} s" for a, v in r["leader_s"].items()) + "."]
    if rel:
        out.append(f"- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= "
                   f"{rel['gap_min']} mm apart; {rel['eta']} mm cells; {rel['domain_cells']} of {rel['cells']} cells "
                   f"certified; {rel['backend']}, pFaces = numpy: {rel['pfaces_equals_numpy']}): "
                   f"{rel['pairs_certified']} pairs certified, {rel['pairs_refused']} refused.")
    out.append("")
    for e in r["events"]:
        if "leg" in e:
            e = dict(e, t=f"{e['t']} ({e['leg']})")
        if e["event"] in ("elect", "flip"):
            d = e.get("to_target_mm")
            out.append(f"- plan t {e['t']} s: right of way to the **{names[e['leader']]}** ({e.get('rule', e['event'])}"
                       + (f"; to target: knife {d['right']} mm, gripper {d['left']} mm" if d else "") + ")")
        elif e["event"] == "make_way":
            out.append(f"- plan t {e['t']} s: {names[e['arm']]} makes way toward {[round(v) for v in e['target']]}"
                       + (f" ({e['how']})" if e.get("how") else ""))
        elif e["event"] == "rejoin":
            out.append(f"- plan t {e['t']} s: {names[e['arm']]} rejoins its route at {[round(v) for v in e['at']]}")
        elif e["event"] == "release":
            out.append(f"- plan t {e['t']} s: {names[e['leader']]} at its goal, roles released")
        else:
            out.append(f"- plan t {e['t']} s: {e['event']}")
    return out + [""]


def read_lab_joints(cfg, timeout=3.0):
    """The lab arms' current joints (deg), read only from the feedback port (30004)."""
    import time
    from nova2scots import live
    readers = {a: live.ArmReader(a, cfg.arms[a].ip) for a in ARMS}
    try:
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end and any(r.latest is None for r in readers.values()):
            time.sleep(0.05)
        missing = [a for a, r in readers.items() if r.latest is None]
        if missing:
            raise SystemExit(f"no feedback from the lab arms {missing}: are they powered and on the robot network?")
        return {a: [float(v) for v in r.latest["q"]] for a, r in readers.items()}
    finally:
        for r in readers.values():
            r.close()


def rehearsal_start(cfg, args):
    """--rehearse-from-lab / --rehearse-from-home: where the fake arms of a --rehearse --goto-start begin (else nova2's
    teleop start, arms.<arm>.start_joints_deg)."""
    if args.rehearse_from_lab and args.rehearse_from_home:
        raise SystemExit("--rehearse-from-lab and --rehearse-from-home exclude each other")
    if (args.rehearse_from_lab or args.rehearse_from_home) and not (args.rehearse and args.goto_start):
        raise SystemExit("--rehearse-from-lab / --rehearse-from-home need --rehearse --goto-start")
    if args.rehearse_from_lab:
        cfg.rehearsal_start = read_lab_joints(cfg)
        print("  rehearsal starts from the lab arms' current joints: "
              + "; ".join(f"{a} {np.round(q, 1).tolist()}" for a, q in cfg.rehearsal_start.items()))
    elif args.rehearse_from_home:
        from nova2scots import hardware
        cfg.rehearsal_start = {a: q.tolist() for a, q in hardware.home_joints(cfg, ARMS).items()}
        print("  rehearsal starts from the raised home (arms.<arm>.home_joints_deg, where --home-after leaves the arms)")


def real_arm_run(cfg, args, p, ctrls, info, t_all, online=None):
    """--hardware (the real arms) or --rehearse (the same code path on the fake controllers and a fake wrist).
    online: --online (the joint SCOTS move from the measured tips every 0.1 s, no recorded plan)."""
    import os
    import subprocess
    from nova2scots.robot_io import CONFIRM_PHRASE, hardware_gates, normalize_phrase, phrase_ok
    if args.hardware and (args.rehearse or args.phrase):
        raise SystemExit("--hardware cannot be combined with --rehearse or --phrase")   # (argparse already refuses)
    robot = "hardware" if args.hardware else "rehearsal"
    gates = hardware_gates(cfg, list(ARMS))
    print(f"3/5 {'THE REAL ARMS' if args.hardware else 'REHEARSAL of the real-arm path (fake controllers, fake wrist)'}")
    if args.hardware and gates:
        raise SystemExit("REFUSED: " + "; ".join(gates))
    for g in gates:
        print(f"  [rehearsal] on the real arms this would be REFUSED: {g}")
    procs = []
    if args.rehearse:
        from nova2scots.fake_wrist import FAKE_ROS_DOMAIN
        os.environ["ROS_DOMAIN_ID"], os.environ["ROS_LOCALHOST_ONLY"] = FAKE_ROS_DOMAIN, "1"
        held = [f"--held={a}:" + ":".join(f"{v:g}" for v in cfg.arms[a].held_wrist_deg) for a in ARMS
                if cfg.arms[a].get("held_wrist_deg")]
        procs.append(subprocess.Popen([sys.executable, "-m", "nova2scots.fake_wrist", "--duration", "7200", *held],
                                      cwd=config.ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT))
        time.sleep(1.0)
    if online is not None:
        print(f"  ONLINE joint SCOTS: every 0.1 s the certified move of both arms from the measured tips (no recorded "
              f"plan); tip speed <= {cfg.safety.hardware_speed_cap:g} mm/s; runtime monitors ON (backup)")
    else:
        c = p["report"]["checks"]
        print(f"  plan: {c['duration_s']:.1f} s (x{simrun.time_scale(cfg, args.task, robot, p):.1f} under the "
              f"{cfg.safety.hardware_speed_cap:g} mm/s cap); tips >= {c['min_tip_separation']:.0f} mm, shafts >= "
              f"{c['min_shaft_distance']:.0f} mm, keep-outs >= {c['min_keepout_margin']:.0f} mm; every input certified")
    print(f"  {'the arms will first move slowly to the plan start (--goto-start)' if args.goto_start else 'the arms must already be at the plan start'}")
    print("  STOP: hardware e-stop, or Ctrl+C here (the arms stop and hold)")
    if args.no_sponge_setup:
        print("  NO-SPONGE-SETUP RUN: the sponge setup (frame, load cells, sponge) must be REMOVED from the table; its sensor checks "
              "are off for this run only")
        if robot == "hardware" and input('  type "SETUP REMOVED" to confirm: ').strip() != "SETUP REMOVED":
            raise SystemExit("not confirmed: nothing was sent")
    # the typed phrase guards the REAL arms only; a rehearsal drives the fake controllers, so it starts without one
    # checked HERE, before anything (instruments included) is commanded; a mismatch asks again, nothing was sent
    phrase = ""
    if robot == "hardware":
        try:
            import readline  # noqa: F401  (line editing: Backspace / arrow keys edit the line instead of adding codes)
        except ImportError:
            pass
        for attempt in range(3):
            phrase = input(f'  type "{CONFIRM_PHRASE}" to start: ')
            if phrase_ok(phrase):
                break
            got = normalize_phrase(phrase)
            at = next((i for i, (x, y) in enumerate(zip(got, CONFIRM_PHRASE)) if x != y), min(len(got), len(CONFIRM_PHRASE)))
            print(f"  not the phrase (nothing was sent): received {phrase!r}; differs from character {at + 1} "
                  f"({got[at:at + 12]!r} vs {CONFIRM_PHRASE[at:at + 12]!r})")
        else:
            raise SystemExit("\nSTOPPED (nothing was sent): the confirmation phrase was not typed")
    stamp = time.strftime("%Y%m%d-%H%M%S")
    name = args.task + ("_online" if online is not None else "") + ("_first_run" if args.first_run else "") \
        + (f"_demo{args.demo}" if args.demo else "") + ("_no_sponge_setup" if args.no_sponge_setup else "")
    out = config.ROOT / "results" / ("hardware" if args.hardware else "rehearsal") / f"{name}_{stamp}"
    try:
        done = run_one(cfg, args, p, ctrls, robot, out, info, (), confirmation=phrase, online=online)
        if done is None:
            if out.exists() and not any(out.iterdir()):
                out.rmdir()                                    # (nothing was recorded)
            print(f"\n(total {time.monotonic() - t_all:.0f} s) the arms are at the start of {args.task}; no task was run")
            return
        scene, traj, series = done
    except (RuntimeError, PermissionError, ConnectionError) as e:
        raise SystemExit(f"\nSTOPPED (nothing more is sent; the arms hold): {e}")
    finally:
        for pr in procs:
            pr.terminate()
    print(f"\n(total {time.monotonic() - t_all:.0f} s) outputs in {out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", default="swap", help="a task of config/params.yaml (or of --setup)")
    ap.add_argument("--setup", help="a task setup laid over config/params.yaml, e.g. task_setups/rcm/params_rcm.yaml")
    ap.add_argument("--robot", choices=("fake", "sim"), default="fake",
                    help="fake: fake Nova 2 controllers in real time (default); sim: simulated tip plants")
    ap.add_argument("--backend", choices=("auto", "pfaces", "numpy"), default="auto", help="synthesis backend")
    ap.add_argument("--no-viewer", action="store_true", help="do not open the MuJoCo window at the end")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--monitors", action="store_true", help="--online: keep the runtime monitors on (default off)")
    ap.add_argument("--online", action="store_true",
                    help="online joint SCOTS (coop pairs: joint): every 0.1 s the move from the measured tips, no "
                         "recorded plan; the reach tables are built at startup (with --hardware: the real arms, monitors on)")
    real = ap.add_mutually_exclusive_group()
    real.add_argument("--hardware", action="store_true",
                    help="stream the checked plan to the REAL arms (needs: tips verified, bases registered, arms enabled "
                         "in nova2, the fork's gripper nodes in locked mode, and the typed confirmation)")
    real.add_argument("--rehearse", action="store_true",
                    help="the --hardware code path on the fake controllers + a fake wrist (practise the lab run)")
    ap.add_argument("--home-after", action="store_true",
                    help="with --hardware / --rehearse: when the task finished, move both arms slowly back to the home "
                         "pose (teleop start) along a model-checked path")
    ap.add_argument("--goto-start", action="store_true",
                    help="with --hardware / --rehearse: first move the arms slowly (5 deg/s, model-checked path) to the "
                         "plan start")
    ap.add_argument("--reach-margin", action="store_true",
                    help="task swap, simulation only: compute how far the whole plan could be lifted (the lift search "
                         "re-plans at up to 8 raised heights: about 15 minutes); without it the cached value is shown")
    ap.add_argument("--start-only", action="store_true",
                    help="with --hardware / --rehearse: only set the wrists and move both arms to the task's plan start "
                         "(the slow, model-checked move of --goto-start), then stop there; the task itself is not run")
    ap.add_argument("--demo", type=int, metavar="LEGS",
                    help="demo: the checked swap back and forth LEGS times at the plan's own speed (safety.demo, "
                         "36 mm/s cap: smooth, no stop-go), starting from the plan end nearest the arms")
    ap.add_argument("--rehearse-from-lab", action="store_true",
                    help="with --rehearse --goto-start: the fake arms start where the LAB arms are now (read only, "
                         "feedback port 30004), so the goto is rehearsed from the real pose")
    ap.add_argument("--rehearse-from-home", action="store_true",
                    help="with --rehearse --goto-start: the fake arms start at the raised home (arms.<arm>.home_joints_deg: "
                         "where --home-after leaves the lab arms)")
    ap.add_argument("--phrase", help=argparse.SUPPRESS)          # unused (kept so --hardware --phrase is still refused)
    ap.add_argument("--no-sponge-setup", "--no-rig", dest="no_sponge_setup", action="store_true",
                    help="the very first motion, with the sponge setup REMOVED: the setup's sensor checks (load-cell force, "
                         "camera / sponge drift) are off for this run only; every keep-out and every other check stays on")
    ap.add_argument("--first-run", action="store_true",
                    help="the cautious first real-arm run: the same checked swap shifted up safety.first_run.lift_mm "
                         "(50 mm, re-checked against everything) under half the tip-speed cap (5 mm/s); works with "
                         "every robot (preview it on the fake controllers first)"),
    ap.add_argument("--inject", choices=fl.SCENARIOS + ("all",),
                    help="fault injection scenario (faults.<name> in the config); 'all' runs every one and writes "
                         "results/sim/fault_table.md")
    args = ap.parse_args()
    if args.start_only:
        if not (args.hardware or args.rehearse):
            raise SystemExit("--start-only needs --hardware or --rehearse")
        args.goto_start, args.home_after = True, False       # (it goes there and stays there)
    base_cfg = config.load_setup(args.setup) if args.setup else config.load()
    if args.task not in base_cfg.tasks:
        raise SystemExit(f"unknown task {args.task!r}; tasks: {', '.join(sorted(base_cfg.tasks))}")
    cfg = config.for_task(base_cfg, args.task)                 # held wrists for a task that sets them (T8)
    t_all = time.monotonic()
    for a in ARMS:
        if cfg.arms[a].get("held_wrist_deg"):
            print(f"  {a} wrist held at roll / pitch / yaw {cfg.arms[a].held_wrist_deg} deg for this task")

    print("1/5 safety controllers (SCOTS safety, both arms)")
    ctrls, srcs = {}, []
    for a in ARMS:
        ctrls[a], i = synthesis.load_or_synthesize(cfg, a, args.backend)
        srcs.append(f"{a} {i['source']}")
        extra = f", pFaces = numpy: {i['pfaces_equals_numpy']}" if "pfaces_equals_numpy" in i else ""
        print(f"  {a}: {i['source']}, {int(ctrls[a].domain.sum())} certified cells of {len(ctrls[a].domain)}{extra}")

    online = None
    if args.online:
        if args.inject or args.demo or args.first_run:
            raise SystemExit("--online runs without --inject / --demo / --first-run")
        from nova2scots import online as online_mod
        print("2/5 online joint SCOTS: reach tables (built once, then loaded)")
        online = online_mod.OnlineDriver(cfg, args.task, ctrls)
        # (the real-arm path: the runtime monitors always on, the backup; user 2026-12-22)
        online.monitors = bool(args.monitors) or bool(args.hardware or args.rehearse)
        print(f"  monitors: {'ON (backup)' if online.monitors else 'OFF (SCOTS alone)'}")
        online.prepare()
        p = online.start_plan()
        info = {"task": args.task, "controllers": "; ".join(srcs), "plan": "online (joint SCOTS every 0.1 s)"}
        if args.hardware or args.rehearse:
            rehearsal_start(cfg, args)
            cfg.online_active = True                       # (robot_io.hardware_gates: safety.online.allow_cad_tips)
            return real_arm_run(cfg, args, p, ctrls, info, t_all, online=online)
        robot = args.robot
        if robot == "fake" and not fake.available():
            robot = "sim"
        print(f"3/5 online run ({'fake Nova 2 controllers' if robot == 'fake' else 'simulated arms'}, dry run)")
        out = config.ROOT / "results" / "sim" / (args.task + "_online")
        run_one(cfg, args, p, ctrls, robot, out, info, (), online=online)
        print(f"\n(total {time.monotonic() - t_all:.0f} s) outputs in {out}")
        return
    print("2/5 two-arm plan + checks")
    try:
        p = planning.load_or_make_plan(cfg, ctrls, args.task, args.backend)
    except RuntimeError as error:
        raise SystemExit(f"no safe plan, nothing streamed: {error}")
    c = p["report"]["checks"]
    print(f"  {p['source']}: {c['duration_s']:.1f} s; tips >= {c['min_tip_separation']:.1f} mm, shafts >= "
          f"{c['min_shaft_distance']:.1f} mm, keep-outs >= {c['min_keepout_margin']:.1f} mm, "
          f"{c['uncertified_substeps']} of {c['substeps']} sub-steps uncertified")

    from nova2scots import reach as reach_mod

    def synth_all(c):
        return {a: synthesis.load_or_synthesize(c, a, args.backend, log=lambda *x: None)[0] for a in ARMS}
    if args.task == "swap":                                        # the lift search shifts the swap's targets
        # a reported number only: read from the cache; computed (about 15 minutes of re-planning at raised heights)
        # only on request, never on the real-arm path
        margin = reach_mod.reach_margin(cfg, p, synth_all, args.task,
                                        compute=bool(args.reach_margin) and not (args.hardware or args.rehearse))
        if margin is None:
            print("  reach margin: not cached for this plan, skipped (--reach-margin computes it: about 15 minutes)")
        else:
            print(f"  reach margin: the plan lifts up to +{margin['max_lift_mm']:g} mm (searched to +{margin['lift_searched_to_mm']:g});"
                  f" reach keep-outs knife {margin['reach_keepout_mm']['right']} / gripper {margin['reach_keepout_mm']['left']} mm")
            p["report"]["reach_margin"] = margin
    for q in p["report"].get("probe_points", []):
        print(f"  probe point ({q['point'][0]:g}, {q['point'][1]:g}): knife down to z {q['lowest_z']:g} mm "
              f"({q['above_sponge_mm']:+g} mm from the sponge top)")

    if args.first_run:
        if args.inject:
            raise SystemExit("--first-run is for the real-arm run (and its preview), not for fault injection")
        from nova2scots import firstrun
        fr = cfg.safety.first_run
        print(f"2b/5 FIRST RUN: the plan raised up to +{fr.lift_mm:g} mm, tip-speed cap {fr.speed_cap:g} mm/s; safety "
              "controllers for the raised workspace, then the full plan check again")

        def synth(c):
            out = {}
            for a in ARMS:
                out[a], i = synthesis.load_or_synthesize(c, a, args.backend, log=lambda *x: None)
            return out
        try:
            cfg_fr, ctrls_fr, p = firstrun.best_first_run(cfg, p, synth)
        except RuntimeError as error:
            raise SystemExit(f"first run refused, nothing streamed: {error}")
        srcs.append(f"first run +{cfg_fr.first_run_active['lift_mm']:g} mm at {cfg_fr.first_run_active['speed_cap']:g} mm/s")
        c = p["report"]["checks"]
        print(f"  {p['source']}: tips >= {c['min_tip_separation']:.1f} mm, shafts >= {c['min_shaft_distance']:.1f} mm, "
              f"keep-outs >= {c['min_keepout_margin']:.1f} mm, {c['uncertified_substeps']} of {c['substeps']} "
              "sub-steps uncertified")
        cfg, ctrls = cfg_fr, ctrls_fr

    if args.demo:
        if args.inject or args.first_run:
            raise SystemExit("--demo cannot be combined with --inject or --first-run")
        if args.demo < 1:
            raise SystemExit("--demo needs at least 1 leg")
        from nova2scots import demo
        start = "forward"
        tk = cfg.tasks[args.task]
        # start -> goal tasks (the swaps) may start from their END: run backwards they are the same task (a collaborative
        # one is planned again from its goals, demo.back_nodes); a cut, probe or side cut always runs forward
        reversible = (tk.get("mode") in ("cross", "orbit") or args.task == "t1_2"
                      or (tk.get("mode") == "coop" and (tk.get("coop") or {}).get("route", "goal") == "goal"))
        if (args.hardware or args.rehearse_from_lab) and reversible and not cfg.tasks[args.task].get("disturbance"):
            # only the swaps may start from their END (run backwards they are the same task); a cut, probe or
            # side cut always runs forward (2026-11-19: T8 started "back", i.e. reversed - fixed)
            q_now = read_lab_joints(cfg)                      # (T4 always runs forward: its goals move with the sponge)
            start, dist = demo.nearest_end(p, q_now)
            print(f"  demo: the arms are {dist:.1f} deg (max joint) from the plan's {'start' if start == 'forward' else 'end'}: "
                  f"the first leg goes {start}")
        cfg = demo.demo_config(cfg)
        try:
            p = demo.demo_plan(cfg, p, ctrls, args.demo, start, float(cfg.safety.demo.pause_s))
        except RuntimeError as error:
            raise SystemExit(f"demo refused, nothing streamed: {error}")
        c = p["report"]["checks"]
        srcs.append(f"demo {args.demo} legs at {cfg.safety.hardware_speed_cap:g} mm/s cap")
        print(f"2b/5 DEMO: {args.demo} legs from the {start} end, {c['duration_s']:.1f} s; re-checked: tips >= "
              f"{c['min_tip_separation']:.1f} mm, shafts >= {c['min_shaft_distance']:.1f} mm, keep-outs >= "
              f"{c['min_keepout_margin']:.1f} mm, {c['uncertified_substeps']} of {c['substeps']} sub-steps uncertified")

    spec = cfg.tasks[args.task].get("disturbance")
    if spec:                                                      # T4: the moved scene, prepared before streaming
        if args.inject or args.first_run:
            raise SystemExit("the T4 disturbance cannot be combined with --inject or --first-run")
        if args.hardware and not args.demo:
            raise SystemExit("T4 on the real arms runs as --demo 1 (the demo speed cap)")
        from nova2scots import disturbance as dmod
        cfg_m = dmod.moved_cfg(cfg, args.task, spec.shift_xy)
        print(f"2c/5 T4: safety controllers for the sponge platform moved {list(spec.shift_xy)} mm, then the swap + "
              "shift checked on the moved scene")
        ctrls_m = synth_all(cfg_m)
        try:
            p_m = dmod.moved_plan(cfg_m, p, ctrls_m, spec.shift_xy)
        except RuntimeError as error:
            raise SystemExit(f"T4 refused, nothing streamed: {error}")
        c = p_m["report"]["checks"]
        print(f"  moved scene: {c['duration_s']:.1f} s; tips >= {c['min_tip_separation']:.1f} mm, shafts >= "
              f"{c['min_shaft_distance']:.1f} mm, keep-outs >= {c['min_keepout_margin']:.1f} mm, "
              f"{c['uncertified_substeps']} of {c['substeps']} sub-steps uncertified")
        args.disturbance = dmod.Disturbance(cfg_m, ctrls_m, p_m, spec, keyboard=bool(args.hardware or args.rehearse))
        if args.hardware or args.rehearse:
            print("  T4 ON THE REAL ARMS: during the swap press Enter = both arms HOLD; slide the platform "
                  f"{list(spec.shift_xy)} mm (to the tape mark), hand out; press Enter again = resume")
        else:
            print(f"  T4 simulated operator: Enter at {spec.sim_hold_at:.0%} of the plan, again {spec.sim_hold_s:g} s later")

    mode = cfg.tasks[args.task].get("mode")
    legs = [cfg.tasks[l["task"]].get("mode") for l in cfg.tasks[args.task].get("legs", [])]
    if mode in ("cut", "side_cut", "probe") or "side_cut" in legs:
        from nova2scots.belief import SpongeBelief, describe       # ROB8501 L17: is a touch-scan worth it first?
        decision = SpongeBelief.load(cfg).decide(cfg, args.task)
        print("  " + describe(decision))
        srcs.append(f"L17 scan decision: {decision['choice']} (b aligned {decision['b_aligned']:.2f})")

    robot = args.robot
    rehearsal_start(cfg, args)
    if args.hardware or args.rehearse:
        if args.inject:
            raise SystemExit("fault injection is never run on the real-arm path")
        return real_arm_run(cfg, args, p, ctrls, info_of(args, srcs, p), t_all)
    if robot == "fake" and not fake.available():
        print("  fake Nova 2 controllers not installed (bash scripts/setup_assets.sh): using the simulated arms")
        robot = "sim"
    info = {"task": args.task, "controllers": "; ".join(srcs), "plan": f"{p['source']} ({p['report']['backend']})",
            "reach_margin": p["report"].get("reach_margin"), "coop": p["report"].get("coop")}
    if args.inject:
        names = fl.SCENARIOS if args.inject == "all" else (args.inject,)
        rows = []
        for i, name in enumerate(names):
            print(f"3/5 [{i + 1}/{len(names)}] fault injection '{name}' ({'fake Nova 2 controllers' if robot == 'fake' else 'simulated arms'}, dry run)")
            out = config.ROOT / "results" / "sim" / "faults" / name
            faults = fl.scenario(cfg, name, simrun.time_scale(cfg, args.task, robot, p))
            row = run_one(cfg, args, p, ctrls, robot, out, dict(info, scenario=name), faults)
            rows.append(row)
            print(f"  -> {'ends safe' if row['ends_safe'] else 'DOES NOT END SAFE'}; reaction "
                  f"{row['reaction_s']} s; monitors {list(row['monitors_fired']) or 'none'}")
            if not row["ends_safe"]:
                print(f"\nSTOPPED: scenario '{name}' did not end safe: {row['checks']}"
                      + (f"; error {row['error']}" if row["error"] else ""))
                break
        nominal_json = config.ROOT / "results" / "sim" / args.task / "summary.json"
        nominal = json.loads(nominal_json.read_text()) if nominal_json.exists() else None
        table = config.ROOT / "results" / "sim" / "fault_table.md"
        (config.ROOT / "results" / "sim" / "faults" / "rows.json").write_text(
            json.dumps(merge_rows(rows), indent=1, default=float))
        table.write_text(fl.fault_table(merge_rows(rows), nominal))
        print()
        print(table.read_text())
        print(f"(total {time.monotonic() - t_all:.0f} s) table: {table}")
        undetected = [r["scenario"] for r in merge_rows(rows) if not r["monitors_fired"] and not r["filter_first_change"]]
        if undetected:
            print(f"WARNING: no monitor or filter reacted in: {', '.join(undetected)}. Every fault-table row should "
                  "show a detection: make that scenario harsher (config faults.*)")
        if not all(r["ends_safe"] for r in rows):
            raise SystemExit(1)
        return
    print(f"3/5 execution through the safety runtime ({'fake Nova 2 controllers' if robot == 'fake' else 'simulated arms'}, dry run)")
    out = config.ROOT / "results" / "sim" / (args.task + ("_first_run" if args.first_run else "") + (f"_demo{args.demo}" if args.demo else "")
                                             + ("_no_sponge_setup" if args.no_sponge_setup else ""))
    scene, traj, series = run_one(cfg, args, p, ctrls, robot, out, info, ())
    print(f"\n(total {time.monotonic() - t_all:.0f} s) outputs in {out}")

    if not args.no_viewer:
        import os
        from nova2scots import playback
        if os.environ.get("DISPLAY"):
            print("5/5 replay in the MuJoCo viewer (close the window to quit)")
            playback.play_interactive(cfg, scene, traj, series, ctrls)
        else:
            print("5/5 no display: skipped the viewer (open results/sim/<task>/video.mp4)")


if __name__ == "__main__":
    main()

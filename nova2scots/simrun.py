"""
Run a checked two-arm plan through the safety runtime (SCOTS filter, monitors, predictive gate, supervisor) on
the fake Nova 2 controllers (real-time ServoJ stream over the robot protocol, dry run: no real arm) or on the
simulated tip plants (offline, faster than real time), and evaluate it.

    result = execute(cfg, plan, controllers, robot="fake")
    summary = evaluate(cfg, plan, result)
"""

import time
from types import SimpleNamespace

import numpy as np

from . import geometry
from .arm import Arm
from .clearance import clearances
from .config import tip_error
from .geometry import arm_offset, base_pose
from .plan import ARMS, PlanOperator
from .robot_io import DryRunRobot, HardwareRobot
from .runtime import Runtime

SETTLE_MM = 3.0           # "arrived": tip within this of the plan's end point (the plan ends inside the goal box)


def execute(cfg, plan, controllers, robot="fake", task_name="swap", log=print):
    """plan: {"t", "right", "left" (world refs, 50 Hz), "q_right", "q_left" (joints along the plan)}."""
    task = cfg.tasks[task_name]
    ex, pl = task.execute, task.plan
    starts = {a: plan[a][0] for a in ARMS}
    fake = None
    scale = 1.0
    if robot == "fake":
        from .fake import FakeControllers
        fake = FakeControllers(cfg, {a: plan[f"q_{a}"][0] for a in ARMS}).__enter__()
        rob = HardwareRobot(cfg, list(ARMS), fake=True)
        # robot_io caps every tip command at safety.hardware_speed_cap (as on the real arms): stretch BOTH schedules
        # by the same factor (paths and relative timing unchanged, so the space-time avoidance still holds)
        scale = max(1.0, 1.2 * pl.u_max / float(cfg.safety.hardware_speed_cap))
    else:
        rob = DryRunRobot(cfg, {a: starts[a] + arm_offset(cfg, a) for a in ARMS})
    u_max = min(pl.u_max, float(cfg.safety.hardware_speed_cap)) if robot == "fake" else pl.u_max
    t = np.asarray(plan["t"]) * scale
    lead = cfg.timing.tau if ex.lookahead else 0.0
    ops = {a: PlanOperator(t, plan[a], arm_offset(cfg, a), ex.gain, u_max, ex.settle, lead=lead) for a in ARMS}
    seq = {"n": 0}

    def nominal(now):
        seq["n"] += 1
        states = rob.state()
        return {a: SimpleNamespace(u=ops[a].command(states[a][0], now), stamp=now, seq=seq["n"]) for a in ARMS}

    rt = Runtime(cfg, controllers, rob, nominal)
    rt.simulated_time = robot != "fake"
    hz = cfg.timing.stream_hz
    steps = int(round((t[-1] + ex.settle + 0.5) * hz))
    log(f"  streaming {'to the fake Nova 2 controllers in real time' if robot == 'fake' else 'to the simulated arms'}: "
        f"{steps / hz:.1f} s" + (f" (plan x{scale:.1f}: hardware tip-speed cap {cfg.safety.hardware_speed_cap:g} mm/s)"
                                 if scale > 1 else ""))
    t_wall = time.monotonic()
    late = 0
    try:
        for k in range(steps):
            now = k / hz
            if robot == "fake":
                sleep = t_wall + now - time.monotonic()
                if sleep > 0:
                    time.sleep(sleep)
                else:
                    late += 1
            rt.tick(now)
            if all(op.done for op in ops.values()):
                break
    finally:
        rob.stop() if robot == "fake" else None
        if fake:
            fake.__exit__(None, None, None)
    return SimpleNamespace(log=rt.log, transitions=rt.transitions(), sent=getattr(rob, "sent", []), scale=scale,
                           t_plan=t, robot=robot, late_ticks=late, wall_s=time.monotonic() - t_wall,
                           ref={a: plan[a] for a in ARMS})


def evaluate(cfg, plan, result, task_name="swap"):
    """Clearances over time, task time, monitor / supervisor events."""
    task = cfg.tasks[task_name]
    rows = {a: [r for r in result.log if r["arm"] == a] for a in ARMS}
    n = min(len(v) for v in rows.values())
    rows = {a: v[:n] for a, v in rows.items()}
    t = np.array([r["t"] for r in rows["right"]])
    arms = {a: Arm(cfg, a) for a in ARMS}
    tips = {a: np.array([r["p"] for r in rows[a]]) - arm_offset(cfg, a) for a in ARMS}
    q = {a: np.array([r["q"] for r in rows[a]]) for a in ARMS}
    theta = {a: np.array([r["theta"] for r in rows[a]]) for a in ARMS}
    base = {a: base_pose(cfg, a)[:3, 3] for a in ARMS}
    keep_names = [b.name for b in geometry.build_world(cfg).keepouts]
    series = {"t": t, "tip_tip": [], "shaft_shaft": [], "shaft_pole": [], "shaft_camera": [],
              "keepout": {a: {k: [] for k in keep_names} for a in ARMS}}
    for k in range(n):
        sh = {a: tuple(s + base[a] for s in arms[a].shaft(q[a][k], theta[a][k])) for a in ARMS}
        c = clearances(cfg, {a: tips[a][k] for a in ARMS}, sh)
        series["tip_tip"].append(c["tip_tip"])
        series["shaft_shaft"].append(c["shaft_shaft"])
        series["shaft_pole"].append(min(c["shaft_pole"].values()))
        series["shaft_camera"].append(min(c["shaft_camera"].values()))
        for a in ARMS:
            for name, d in c["keepout"][a].items():
                series["keepout"][a][name].append(d)
    for key in ("tip_tip", "shaft_shaft", "shaft_pole", "shaft_camera"):
        series[key] = np.array(series[key])
    for a in ARMS:
        series["keepout"][a] = {k: np.array(v) for k, v in series["keepout"][a].items()}
    series["tips"] = tips
    # schedule deviation; task time = both tips within SETTLE_MM of the plan's end points and staying there
    ref = {a: np.column_stack([np.interp(t, result.t_plan, result.ref[a][:, i]) for i in range(3)]) for a in ARMS}
    dev = {a: float(np.max(np.linalg.norm(tips[a] - ref[a], axis=1))) for a in ARMS}
    goal = {a: np.asarray(task[f"goal_{a}"], float) for a in ARMS}
    err = {a: np.linalg.norm(tips[a] - goal[a], axis=1) for a in ARMS}
    end = {a: np.linalg.norm(tips[a] - result.ref[a][-1], axis=1) for a in ARMS}
    inside = (end["right"] <= SETTLE_MM) & (end["left"] <= SETTLE_MM)
    done = next((t[k] for k in range(n) if inside[k:].all()), None)
    events = []
    for a, trs in result.transitions.items():
        for tt, frm, to, why in trs:
            events.append({"t": round(float(tt), 2), "arm": a, "event": f"{frm} -> {to}", "reason": why})
    failures = {}
    for a in ARMS:
        for r in rows[a]:
            for name in filter(None, r["failed"].split(",")):
                f = failures.setdefault(f"{a}: {name}", {"first_t": round(float(r["t"]), 2), "ticks": 0})
                f["ticks"] += 1
    decisions = [r for a in ARMS for r in rows[a] if r["decision"]]
    keep_min = {a: {k: float(v.min()) for k, v in series["keepout"][a].items()} for a in ARMS}
    summary = {
        "robot": "fake Nova 2 controllers (dry run, real-time ServoJ stream)" if result.robot == "fake" else
                 "simulated tip plants (dry run)",
        "task_time_s": None if done is None else round(float(done), 2),
        "plan_duration_s": round(float(plan["t"][-1]), 2),
        "time_scale": round(result.scale, 2),
        "executed_duration_s": round(float(t[-1]), 2),
        "final_error_to_plan_end_mm": {a: round(float(end[a][-1]), 1) for a in ARMS},
        "final_error_to_task_goal_mm": {a: round(float(err[a][-1]), 1) for a in ARMS},
        "goal_tolerance_mm": task.goal_tolerance,
        "max_deviation_from_plan_mm": {a: round(dev[a], 1) for a in ARMS},
        "min_tip_tip_mm": round(float(series["tip_tip"].min()), 1),
        "tip_tip_threshold_mm": cfg.monitors.tip_separation_R + tip_error(cfg, "right") + tip_error(cfg, "left"),
        "min_shaft_shaft_mm": round(float(series["shaft_shaft"].min()), 1),
        "min_shaft_pole_mm": round(float(series["shaft_pole"].min()), 1),
        "min_shaft_camera_mm": round(float(series["shaft_camera"].min()), 1),
        "shaft_threshold_mm": cfg.monitors.shaft_min_distance,
        "min_keepout_margin_mm": {a: {k: round(v, 1) for k, v in keep_min[a].items()} for a in ARMS},
        "modes": sorted({r["mode"] for a in ARMS for r in rows[a]}),
        "supervisor_events": events,
        "monitor_failures": failures,
        "filter_modified_fraction": round(float(np.mean([r["modified"] for r in decisions])), 3) if decisions else 0.0,
        "servoj_commands_streamed": len(result.sent),
        "late_ticks": result.late_ticks,
    }
    return summary, series, {"tips": tips, "q": q, "theta": theta, "ref": ref,
                             "mode": {a: [r["mode"] for r in rows[a]] for a in ARMS}}

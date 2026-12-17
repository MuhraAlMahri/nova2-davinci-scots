"""
Fault injection for the two-arm runs (scripts/run_sim.py --inject <scenario>). The scenarios are in config/params.yaml
(faults.<scenario>: a list of {kind, arm, t: [t0, t1], value}); times are seconds from the start of the run.

Kinds (where the fault enters the command path):
    into_sponge      operator command: drive the tip at full speed at the bottom of the sponge   (nominal command)
    toward_other     operator command: drive the tip at full speed at the other arm's tip         (nominal command)
    freeze_feedback  the arm's state feedback stops updating (same joints, same stamp)            (robot state)
    slow             the arm executes only `value` x each command (e.g. 0.5 = half speed)         (robot side)
    stall            every control tick takes `value` s (fake controllers: a real stall; sim: reported duration)

    faults = scenario(cfg, "arms_converge")
    robot = FaultyRobot(robot, faults)                # wraps any robot (fake controllers or simulated arms)
    u = command_faults(faults, now, states, offsets, u, u_max)
    row = assess(cfg, "arms_converge", faults, summary, series, result)
    fault_table(rows) -> markdown
"""

from dataclasses import dataclass

import numpy as np

SCENARIOS = ("unsafe_command", "stale_feedback", "slow_tracking", "missed_deadline", "arms_converge")
ACTIVE_MODES = ("NOMINAL", "DEGRADED")
DETECT_MARGIN = 2.0      # s after a fault window in which monitor failures / mode changes count as its detection


@dataclass
class Fault:
    kind: str
    arm: str | None
    t0: float
    t1: float
    value: float | None = None

    def active(self, now):
        return self.t0 <= now < self.t1

    def describe(self):
        who = f"{self.arm} ({'knife' if self.arm == 'right' else 'gripper'})" if self.arm else "both arms"
        span = f"t = {self.t0:.1f}-{self.t1:.1f} s"
        return {"into_sponge": f"{who}: operator command at full speed into the sponge, {span}",
                "toward_other": f"{who}: operator command at full speed toward the other tip, {span}",
                "freeze_feedback": f"{who}: state feedback frozen, {span}",
                "slow": f"{who}: tracks at {100 * (self.value or 0):.0f} % of the commanded speed, {span}",
                "stall": f"control loop: every tick takes {1000 * (self.value or 0):.0f} ms, {span}"}[self.kind]


def scenario(cfg, name, scale=1.0):
    """The scenario's faults with their windows in run time: the config gives plan time, x scale (the run's
    time stretch; 2.4 on the fake controllers under the hardware speed cap)."""
    if name not in SCENARIOS:
        raise KeyError(f"unknown scenario {name!r}; choose from {', '.join(SCENARIOS)}")
    out = []
    for f in cfg.faults[name]:
        out.append(Fault(f["kind"], f.get("arm"), scale * float(f["t"][0]), scale * float(f["t"][1]),
                         None if f.get("value") is None else float(f["value"])))
    return out


def stall_seconds(faults, now):
    return max((f.value for f in faults if f.kind == "stall" and f.active(now)), default=0.0)


def command_faults(faults, now, states, offsets, u, u_max, cfg):
    """Replace the nominal (operator) commands while an operator fault is active. states: robot.state();
    offsets: arm base offsets (world = base - offset); u: {arm: nominal u}."""
    u = dict(u)
    for f in faults:
        if not f.active(now) or f.kind not in ("into_sponge", "toward_other"):
            continue
        p = states[f.arm][0]
        if f.kind == "into_sponge":
            sp = cfg.task.sponge
            target = np.array([*sp.center_xy, sp.top_z - sp.thickness], float) + offsets[f.arm]   # sponge bottom
        else:
            other = next(a for a in states if a != f.arm)
            target = states[other][0] - offsets[other] + offsets[f.arm]
        d = target - p
        n = np.max(np.abs(d))
        u[f.arm] = d * (u_max / n) if n > 1e-9 else np.zeros(3)
    return u


class FaultyRobot:
    """Wraps a robot (HardwareRobot(fake=True) or DryRunRobot) and injects robot-side faults."""

    def __init__(self, robot, faults, clock):
        self.robot, self.faults, self.clock = robot, faults, clock      # clock() -> run time (s)
        self.frozen = {}

    def __getattr__(self, name):
        return getattr(self.robot, name)

    def state(self):
        s = self.robot.state()
        now = self.clock()
        for a in list(s):
            if any(f.kind == "freeze_feedback" and f.arm == a and f.active(now) for f in self.faults):
                s[a] = self.frozen.setdefault(a, s[a])
            else:
                self.frozen.pop(a, None)
        return s

    def command(self, arm, u, dt, **kw):
        now = self.clock()
        k = next((f.value for f in self.faults if f.kind == "slow" and f.arm == arm and f.active(now)), None)
        if k is not None and u is not None:
            u = np.asarray(u, float) * k
        return self.robot.command(arm, u, dt, **kw)


# ------------------------------------------------------------------------------------------------- assessment

def safety_limits(cfg, summary):
    return {"tip_tip": summary["tip_tip_threshold_mm"], "shaft": cfg.monitors.shaft_min_distance, "keepout": 0.0}


def assess(cfg, name, faults, summary, series, result):
    """One fault-table row: what was injected, what reacted and when, clearances, whether the run ended safe.
    Clearances come from evaluate(), which uses the arms' TRUE state (not a frozen / faulted feedback)."""
    t0 = min(f.t0 for f in faults)
    t_end = max(f.t1 for f in faults)
    # detection counts only from the fault start to DETECT_MARGIN after its end (later events are listed apart)
    rows = [r for r in result.log if t0 - 1e-9 <= r["t"] <= t_end + DETECT_MARGIN]
    monitors, filt = {}, None
    for r in rows:
        for m in filter(None, r["failed"].split(",")):
            first = monitors.setdefault(m, {"t": r["t"], "arms": []})
            if r["arm"] not in first["arms"]:
                first["arms"].append(r["arm"])
        if r["modified"] and filt is None:
            filt = (r["t"], r["arm"])
    events = [e for e in summary["supervisor_events"] if t0 - 1e-9 <= e["t"] <= t_end + DETECT_MARGIN]
    later = [e for e in summary["supervisor_events"] if e["t"] > t_end + DETECT_MARGIN]
    reactions = [v["t"] for v in monitors.values()] + ([filt[0]] if filt else []) + [e["t"] for e in events]
    reaction = (min(reactions) - t0) if reactions else None
    lim = safety_limits(cfg, summary)
    keep = min(min(v.values()) for v in summary["min_keepout_margin_mm"].values())
    shaft = min(summary["min_shaft_shaft_mm"], summary["min_shaft_pole_mm"], summary["min_shaft_camera_mm"],
                summary.get("min_shaft_obstacle_mm", float("inf")))
    # the end state: both tips (nearly) at rest over the last 0.5 s, no arm left retracting
    t = series["t"]
    last = t >= t[-1] - 0.5
    speed = {a: float(np.linalg.norm(series["tips"][a][last][-1] - series["tips"][a][last][0]) / max(t[last][-1] - t[last][0], 1e-6))
             for a in ("right", "left")}
    final_modes = {a: result.final_modes[a] for a in ("right", "left")}
    checks = {
        "tips_apart": summary["min_tip_tip_mm"] >= lim["tip_tip"],
        "shafts_apart": shaft >= lim["shaft"],
        "out_of_keepouts": keep > lim["keepout"],
        "at_rest": max(speed.values()) < 1.0,
        "no_retract_pending": "BACKUP_RETRACT" not in final_modes.values(),
        "no_error": result.error is None,
    }
    return {
        "scenario": name,
        "injected": [f.describe() for f in faults],
        "fault_window_s": [t0, t_end],
        "monitors_fired": {m: {"t": round(v["t"], 2), "arm": "+".join(v["arms"])}
                           for m, v in sorted(monitors.items(), key=lambda kv: kv[1]["t"])},
        "recovered": all(m in ACTIVE_MODES for m in final_modes.values()),
        "filter_first_change": None if filt is None else {"t": round(filt[0], 2), "arm": filt[1]},
        "filter_modified_fraction": summary["filter_modified_fraction"],
        "mode_changes": events,
        "later_mode_changes": len(later),
        "reaction_s": None if reaction is None else round(reaction, 3),
        "min_tip_tip_mm": summary["min_tip_tip_mm"],
        "min_shaft_mm": round(shaft, 1),
        "min_shaft_shaft_mm": summary["min_shaft_shaft_mm"],
        "min_keepout_mm": round(keep, 1),
        "limits": lim,
        "task_time_s": summary["task_time_s"],
        "final_modes": final_modes,
        "final_speed_mm_s": {a: round(v, 2) for a, v in speed.items()},
        "checks": checks,
        "ends_safe": all(checks.values()),
        "error": result.error,
        "robot": summary["robot"],
    }


def _modes_text(events):
    if not events:
        return "none"
    out = []
    for e in events:
        frm, to = e["event"].split(" -> ")
        out.append(f"{e['arm']} {to} @ {e['t']:g}")
    return "; ".join(out[:6]) + (f"; +{len(out) - 6} more" if len(out) > 6 else "")


def fault_table(rows, nominal=None):
    """Markdown table for a slide + the details below it."""
    robots = sorted({r.get("robot", "") for r in rows} - {""})
    lines = [f"# Fault injection: task (a) side swap ({'; '.join(robots) or 'dry run'})", "",
             "| scenario | injected | detected by | supervisor | reaction | min tip-tip | min shaft | min keep-out | task | ends safe |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    if nominal and robots and nominal.get("robot") not in robots:
        lines.append(f"| none (nominal) | - | - | (run `run_sim.py --task swap` with the same --robot for this row) | | | | | | |")
        nominal = None
    if nominal:
        lines.append(f"| none (nominal) | - | - | NOMINAL throughout | - | {nominal['min_tip_tip_mm']} | "
                     f"{min(nominal['min_shaft_shaft_mm'], nominal['min_shaft_pole_mm'], nominal['min_shaft_camera_mm'])} | "
                     f"{min(min(v.values()) for v in nominal['min_keepout_margin_mm'].values())} | {nominal['task_time_s']} s | yes |")
    for r in rows:
        det = [f"{m} ({v['arm']})" for m, v in r["monitors_fired"].items()]
        if r["filter_first_change"]:
            det.insert(0, f"SCOTS filter ({r['filter_first_change']['arm']})")
        modes = sorted({e["event"].split(" -> ")[1] for e in r["mode_changes"]})
        sup = ", ".join(modes) if modes else "no change"
        injected = "; ".join(i.split(", t =")[0] for i in r["injected"])
        react = "-" if r["reaction_s"] is None else f"{1000 * r['reaction_s']:.0f} ms"
        lines.append(f"| {r['scenario']} | {injected} | {', '.join(det) or 'nothing'} | {sup} | {react} | "
                     f"{r['min_tip_tip_mm']} | {r['min_shaft_mm']} | {r['min_keepout_mm']} | "
                     f"{'not finished' if r['task_time_s'] is None else str(r['task_time_s']) + ' s'} | "
                     f"{'yes' if r['ends_safe'] else '**NO**'} |")
    if rows:
        lim = rows[0]["limits"]
        lines += ["", f"Distances in mm, minimum over the run. Limits: tip-tip >= {lim['tip_tip']:g} (R_sep + both tip errors), "
                  f"shaft surface (shaft-shaft, shaft-pole, shaft-camera) >= {lim['shaft']:g}, tip to every real keep-out > 0. "
                  "Reaction: from the start of the fault to the first monitor failure, SCOTS filter change or mode change. "
                  "Ends safe: all limits held, both tips at rest at the end, no retract pending, no error.", ""]
    for r in rows:
        lines += [f"## {r['scenario']}", ""]
        lines += [f"- Injected: {i}" for i in r["injected"]]
        lines += [f"- Monitors fired: " + (", ".join(f"{m} ({v['arm']}, first at {v['t']} s)" for m, v in r["monitors_fired"].items()) or "none")]
        if r["filter_first_change"]:
            lines.append(f"- SCOTS filter first changed a command at {r['filter_first_change']['t']} s "
                         f"({r['filter_first_change']['arm']}); {100 * r['filter_modified_fraction']:.1f} % of the commands changed over the run")
        lines.append(f"- Supervisor: {_modes_text(r['mode_changes'])}")
        lines.append(f"- End: modes {r['final_modes']} ({'recovered' if r['recovered'] else 'NOT recovered: holding'}), tip speed {r['final_speed_mm_s']} mm/s, task "
                     f"{'not finished' if r['task_time_s'] is None else 'finished at ' + str(r['task_time_s']) + ' s'}")
        lines.append(f"- Checks: " + ", ".join(f"{k} {'ok' if v else 'FAILED'}" for k, v in r["checks"].items()))
        if r["error"]:
            lines.append(f"- Error: {r['error']}")
        lines.append("")
    return "\n".join(lines) + "\n"

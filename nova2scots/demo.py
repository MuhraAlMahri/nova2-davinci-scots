"""
Demo run (scripts/run_sim.py --demo N): the checked swap driven back and forth N legs at the PLAN's own speed.

    cfg_d = demo_config(cfg)                                  # tip-speed cap safety.demo.speed_cap (36 mm/s)
    plan_d = demo_plan(cfg_d, plan, controllers, legs=4, start="back")   # back, pause, forward, pause, ...

Why the plan's own speed: the plan's inputs lie on the safety controllers' input grid (10 mm/s steps, at most 20 mm/s
per axis). Under a lower cap the run is stretched in time, the stretched velocities fall between grid points, and
the SCOTS filter alternates between neighbouring certified inputs (stop-go at 10 Hz: the jitter of the 2026-11-16
5 mm/s run). At the plan's speed every command is the planned grid input itself. With the cap at 36 mm/s no grid
input the follower can request (|u_i| <= 20, |u| <= 34.6) is ever scaled down (simrun.cap_deviation = 0).

Legs: forward = the plan's nodes; back = for a collaborative start -> goal task, planned from the goals by the same
joint game (back_nodes); otherwise the same nodes in reverse (inputs negated). Consecutive legs are joined by a
hold (zero input) of `pause` s. The WHOLE sequence is checked again with plan.check (tips, shafts, pole, camera,
keep-outs, IK, joint limits, every input certified at every 0.1 s sub-step); nothing streams if it fails.
"""

import copy

import numpy as np

from .plan import ARMS, check


def demo_config(cfg):
    d = cfg.safety.demo
    c = copy.deepcopy(cfg)
    c.safety.hardware_speed_cap = float(d.speed_cap)
    c.demo_active = {"speed_cap": float(d.speed_cap)}
    return c


def back_nodes(cfg, plan):
    """The back leg of a collaborative start -> goal task (mode coop, route goal): PLANNED from the goals by the same
    joint game (a replayed path would not be collaborative, and its reversed inputs need not be certified). None for
    other plans (their back leg is the forward path reversed, re-checked)."""
    rep = plan["report"]
    name = rep.get("task")
    if not name or (rep.get("coop") or {}).get("route") != "goal":
        return None
    from .coop import coop_paths
    paths, _ = coop_paths(cfg, cfg.tasks[name], log=lambda *x: None, reverse=True)
    return {a: paths[a]["p"] for a in ARMS}


def legs_nodes(plan, legs, start="forward", pause=1.0, dt=0.1, back=None):
    """{arm: (p, t)} for `legs` legs alternating from `start`, with `pause` s holds between them. back: {arm: nodes}
    of a planned back leg (else the forward nodes reversed)."""
    order = ["forward", "back"] if start == "forward" else ["back", "forward"]
    out = {}
    for a in ARMS:
        fwd = np.asarray(plan[f"{a}_nodes"], float)[:, :3]
        bwd = fwd[::-1] if back is None else np.asarray(back[a], float)
        seq = []
        for k in range(legs):
            leg = fwd if order[k % 2] == "forward" else bwd
            if seq:
                seq.append(np.repeat(seq[-1][-1:], int(round(pause / dt)), axis=0))   # hold at the turn
                leg = leg[1:]
            seq.append(leg)
        p = np.vstack(seq)
        out[a] = (p, np.arange(len(p)) * dt)
    return out


def demo_plan(cfg_demo, plan, controllers, legs, start="forward", pause=1.0):
    back = back_nodes(cfg_demo, plan) if (legs > 1 or start == "back") else None
    nodes = legs_nodes(plan, legs, start, pause, float(cfg_demo.timing.delta), back)
    paths = {}
    for a, (p, t) in nodes.items():
        paths[a] = {"p": p, "t": t, "u": np.round(np.diff(p, axis=0) / np.diff(t)[:, None], 6)}
    checks, t, ref, joints = check(cfg_demo, paths, controllers)
    if not checks["ok"]:
        raise RuntimeError(f"the {legs}-leg demo fails its checks: {checks}")
    jaws = {}
    for a in ARMS:                                        # jaw opening per node (T8): follows the legs like the nodes
        if f"{a}_jaw" in plan:
            j = np.asarray(plan[f"{a}_jaw"], float)
            order = ["forward", "back"] if start == "forward" else ["back", "forward"]
            seq = []
            for k in range(legs):
                leg = j if order[k % 2] == "forward" else j[::-1]
                if seq:
                    seq.append(np.repeat(seq[-1][-1:], int(round(pause / float(cfg_demo.timing.delta)))))
                    leg = leg[1:]
                seq.append(leg)
            jaws[f"{a}_jaw"] = np.concatenate(seq)
    report = dict(plan["report"], checks=checks, demo={"legs": legs, "start": start, "pause_s": pause,
                                                       "speed_cap": cfg_demo.demo_active["speed_cap"]})
    return {"t": t, "right": ref["right"], "left": ref["left"], "q_right": joints["right"], "q_left": joints["left"],
            "right_nodes": paths["right"]["p"], "left_nodes": paths["left"]["p"],
            "right_node_t": paths["right"]["t"], "left_node_t": paths["left"]["t"],
            "report": report, "source": f"{plan['source']}, demo {legs} legs from the {start} end, re-checked", **jaws}


def nearest_end(plan, q_now):
    """'forward' if the arms (joints, deg) are nearer the plan start than its end, else 'back'; and that distance."""
    d_start = max(float(np.max(np.abs(np.asarray(q_now[a]) - np.asarray(plan[f"q_{a}"][0])))) for a in ARMS)
    d_end = max(float(np.max(np.abs(np.asarray(q_now[a]) - np.asarray(plan[f"q_{a}"][-1])))) for a in ARMS)
    return ("forward", d_start) if d_start <= d_end else ("back", d_end)

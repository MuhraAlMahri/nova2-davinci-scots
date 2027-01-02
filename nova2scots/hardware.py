"""
Real-arm helpers (Block 6): the slow move to the plan's start pose (the Franka setup's "move home" step), checked in the
model before anything moves, and streamed exactly as checked.

    steps, info = plan_goto(cfg, q_now, q_goal)       # a checked dense path [(arm, q)], or (None, reasons)
    goto_start(cfg, robot, q_goal, log=print)          # robot: HardwareRobot (real arms or rehearsal)
    distance_to(cfg, robot, q_goal)                    # mm the tips / shaft ends are from q_goal (START_TOL_MM)

Candidates: straight tip lines with the held tool orientation (IK; every joint step <= 1 deg and singularity-safe), or
straight joint moves; one arm at a time, both orders; the first that passes is used. Every candidate is subdivided
until no tip or shaft end moves more than CHECK_STEP_MM between two checked poses, and every checked pose must have:
    each tip  >= GOTO_KEEPOUT_MM from each real keep-out, and >= GOTO_SPONGE_CLEAR_MM above the sponge while over it;
    tip-tip   >= the tip-tip threshold (R_sep + both tip errors);
    shafts    >= shaft_min_distance from each other, >= obstacle_min_distance from the camera pole, camera, plate, obstacles;
    where the START pose is already closer than a limit (but still clear), never closer than it was there (per item);
    a start pose that is already in contact in the model is refused (the model or the pose is wrong).
Streaming: the checked sequence, at most GOTO_JOINT_DEG_S per joint and safety.hardware_speed_cap at the tips and shaft
ends; stops (ResetRobot) on stale feedback, an alarm / mode change, a lost connection, or a settle timeout.
"""

import itertools
import os
import time

import numpy as np

from .arm import Arm
from .clearance import clearances
from .config import tip_error
from .geometry import base_pose

GOTO_KEEPOUT_MM = 10.0
GOTO_SPONGE_CLEAR_MM = 20.0
GOTO_JOINT_DEG_S = 5.0
CHECK_STEP_MM = 2.0          # max tip / shaft-end motion between two checked poses
CART_JOINT_STEP_DEG = 1.0    # max joint change between two tip-line waypoints (no unchecked swings)
START_TOL_MM = 2.0           # "at the plan start": tips and shaft ends within this
ORDER = ("right", "left")
JOINT_GROUPS = (("wrist J4-6", [3, 4, 5]), ("J2-3", [1, 2]), ("J1", [0]))   # staged goto (fallback)


def _world(cfg, arms, q, theta):
    tips, shafts = {}, {}
    for a, arm in arms.items():
        b = base_pose(cfg, a)[:3, 3]
        tips[a] = arm.tip(q[a], theta[a]) + b
        shafts[a] = tuple(s + b for s in arm.shaft(q[a], theta[a]))
    return tips, shafts


def _points(arm, q, theta):
    """Tip and both shaft ends (planning frame) - what must not jump between checks."""
    t, h = arm.shaft(q, theta)
    return np.array([arm.tip(q, theta), t, h])


def pose_metrics(cfg, arms, q, theta):
    """Every clearance the path check looks at (mm; larger = safer), one entry per keep-out and per pair."""
    tips, shafts = _world(cfg, arms, q, theta)
    from . import housing
    c = clearances(cfg, tips, shafts, {a: housing.frame_R(arm, q[a]) for a, arm in arms.items()})
    sp = cfg.task.sponge
    m = {}
    for a in arms:
        for name, d in c["keepout"][a].items():
            m[f"{a} tip to {name}"] = d
        over = all(abs(tips[a][i] - sp.center_xy[i]) <= sp.size_xy[i] / 2 + 10.0 for i in (0, 1))
        m[f"{a} tip above the sponge"] = tips[a][2] - sp.top_z if over else np.inf
    m["tip-tip"] = c["tip_tip"]
    m["shaft-shaft"] = c["shaft_shaft"]
    for key in ("shaft_pole", "shaft_camera", "shaft_obstacle"):
        for a, d in c.get(key, {}).items():
            m[f"{a} shaft to the {key.split('_')[1]}"] = d
    for name, d in c.get("housing", {}).items():           # 2026-12-12: the instrument housings (limit: as the shafts)
        m[name.replace("-", " to the ") if name != "housing-housing" else name] = d
    # (user 2026-12-31: the real tube_cut run self-collided) each arm's own parts (selfcollision.py, capped at its CAP_MM)
    from .selfcollision import shared
    selfc = shared(cfg)
    for a in arms:
        m[f"{a} arm's own parts"] = selfc.clearance(a, q[a])[0]
    return m


def limit_of(cfg, name):
    g = cfg.get("goto") or {}
    if name.endswith(" tip to depth limit") and g.get("depth_limit_mm") is not None:
        return float(g["depth_limit_mm"])
    if name == "shaft-shaft" and g.get("shaft_shaft_mm") is not None:
        return float(g["shaft_shaft_mm"])
    if " tip to " in name:
        return GOTO_KEEPOUT_MM
    if "above the sponge" in name:
        return GOTO_SPONGE_CLEAR_MM
    if name.endswith(" arm's own parts"):
        return float((cfg.get("joint_limits") or {}).get("self_clearance_mm", 10.0))
    if name == "tip-tip":
        return cfg.monitors.tip_separation_R + tip_error(cfg, "right") + tip_error(cfg, "left")
    if name in ("shaft-shaft", "housing-housing") or name.endswith(" shaft"):
        return cfg.monitors.shaft_min_distance      # the two instruments
    return max(cfg.monitors.shaft_min_distance,     # shaft / housing to the pole, camera, plate, obstacles
               float(cfg.monitors.get("obstacle_min_distance", 0.0)))   # (user 2026-12-20: 10 mm)


def start_problem(start):
    """A start pose already in contact in the model (any clearance <= 0) cannot be relaxed: refuse."""
    bad = [f"{k} {v:.1f} mm" for k, v in start.items() if v <= 0.0]
    return ("the start pose is already in contact in the model (" + ", ".join(bad) + "): the model (base registration) "
            "or the pose is wrong") if bad else None


def check_pose(cfg, arms, q, theta, start=None, per_pose=True):
    """None if the pose is clear, else the reason. Each clearance must meet its limit, or - when the start pose is
    already closer than that limit - at least its own start value (a move may start close to something, never get
    closer to it). per_pose: an arm whose blade is held in the world (rcm.arms.<arm>.blade, wax_layers' knife) has the
    wrist the real path commands at these joints (Arm.wrist), within the instrument node's limits (2027-01-02: the
    rehearsal's move to the wax start asked for yaw 87.503 > 87.5 deg, and the node refuses it)."""
    if per_pose:
        from .instrument_cmd import LIMITS
        theta = dict(theta)
        for a, A in arms.items():
            if a in q and A.pivot is not None and A.pivot.blade_R is not None:
                th = np.asarray(A.wrist(np.asarray(q[a], float)), float)
                if np.any(np.abs(np.degrees(th)) > np.asarray(LIMITS)):
                    return (f"{a} wrist {np.round(np.degrees(th), 1).tolist()} deg beyond the instrument's limits "
                            f"{list(LIMITS)} (its blade held in the world)")
                theta[a] = th
    for name, d in pose_metrics(cfg, arms, q, theta).items():
        lim = limit_of(cfg, name)
        base = start.get(name, np.inf) if start is not None else np.inf
        need = min(lim, base - 0.5)
        if not d >= need:
            return f"{name} {d:.1f} mm (limit {lim:g} mm" + (f", start {base:.1f} mm)" if base < lim else ")")
    return None


def wrist_turn_problem(cfg, q, theta_from, theta_to, n=12):
    """None if the instruments' wrists can turn from theta_from to theta_to (rad per arm) with the ARMS standing still at
    q, else the reason (user 2026-12-12). The task's held wrist is commanded before the arms move: with the arms at
    nova2's teleop start pose T5's / T12's wrist put the knife blade at the camera pole, and nothing checked it. Checked
    at n poses along the turn with the slow moves' limits (a clearance already under its limit may not shrink)."""
    arms = {a: Arm(cfg, a) for a in q}
    f = {a: np.asarray(theta_from[a], float) for a in q}
    t = {a: np.asarray(theta_to[a], float) for a in q}
    start = pose_metrics(cfg, arms, q, f)
    # (2026-12-31, after rope_cut: the knife stood 5.8 mm inside the silicone it cut) a tip inside the cut material is
    # not a contact: check_pose below still keeps it from going any deeper during the turn
    problem = start_problem({k: v for k, v in start.items() if not k.endswith("above the sponge")})
    if problem:
        return problem
    for k in range(1, n + 1):
        why = check_pose(cfg, arms, q, {a: f[a] + (t[a] - f[a]) * k / n for a in q}, start, per_pose=False)
        if why:
            return (f"turning the wrists to this task's held pose HERE would bring {why}, {100 * k // n} % of the way "
                    "through the turn. Nothing was moved. Bring the arms to the home pose first, with the wrists as they "
                    "are (.venv/bin/python scripts/go_home.py), then start the task again")
    return None


def joint_path(q0, q1, step_deg=1.0):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    n = max(1, int(np.ceil(np.max(np.abs(q1 - q0)) / step_deg)))
    return [q0 + (q1 - q0) * k / n for k in range(1, n + 1)]


def cartesian_path(arm, q0, q1, theta, step_mm=2.0):
    """Joints along the straight tip line from FK(q0) to FK(q1) with the held tool orientation, or None if the IK
    jumps (> CART_JOINT_STEP_DEG between waypoints), leaves the singularity-safe region or ends on another branch."""
    t0, t1 = arm.tip(q0, theta), arm.tip(q1, theta)
    n = max(1, int(np.ceil(np.linalg.norm(t1 - t0) / step_mm)))
    out, q = [], np.asarray(q0, float)
    for k in range(1, n + 1):
        qn = arm.ik(t0 + (t1 - t0) * k / n, q, theta)
        if qn is None or np.max(np.abs(qn - q)) > CART_JOINT_STEP_DEG or not arm.singularity_ok(qn):
            return None
        out.append(qn)
        q = qn
    if np.max(np.abs(out[-1] - np.asarray(q1, float))) > 0.5:      # another IK branch: not the plan's start joints
        return None
    return out


def densify(arm, q_from, path, theta, step_mm=CHECK_STEP_MM):
    """Insert joint-space interpolations until no tip / shaft end moves more than step_mm between consecutive poses."""
    out, q = [], np.asarray(q_from, float)
    for qn in path:
        qn = np.asarray(qn, float)
        move = float(np.max(np.linalg.norm(_points(arm, qn, theta) - _points(arm, q, theta), axis=1)))
        n = max(1, int(np.ceil(move / step_mm)))
        for k in range(1, n + 1):
            out.append(q + (qn - q) * k / n)
        q = qn
    return out


def plan_lift_out(cfg, arms, q_now, theta, lift_mm):
    """Arms whose tip starts in or near the sponge (< GOTO_SPONGE_CLEAR_MM above it; any other contact is still refused) go straight
    up lift_mm (held tool orientation), each pose checked like the goto: nothing may get closer than at the start, so
    the tip can only move away from the sponge. Returns (q after the lift, steps, description) or (None, None, reason)."""
    q = {a: np.asarray(v, float) for a, v in q_now.items()}
    start = pose_metrics(cfg, arms, q, theta)
    low = [a for a in arms if start[f"{a} tip above the sponge"] < GOTO_SPONGE_CLEAR_MM]
    other = {k: v for k, v in start.items() if not k.endswith("tip above the sponge")}
    if not low or start_problem(other) or not lift_mm:
        return q, [], ""
    steps = []
    for a in low:
        t0 = arms[a].tip(q[a], theta[a])
        goal = arms[a].ik(t0 + np.array([0.0, 0.0, float(lift_mm)]), q[a], theta[a])
        path = None if goal is None else cartesian_path(arms[a], q[a], goal, theta[a])
        if path is None:
            return None, None, f"no smooth, singularity-safe IK straight up {lift_mm:g} mm for the {a} arm"
        for qa in densify(arms[a], q[a], path, theta[a]):
            q[a] = qa
            w = check_pose(cfg, arms, q, theta, start)
            if w:
                return None, None, f"lifting the {a} arm out of the sponge: {w}"
            steps.append((a, qa))
    return q, steps, f"{' and '.join(low)} first straight up {lift_mm:g} mm clear of the sponge, then "


def plan_goto(cfg, q_now, q_goal, theta=None, lift_mm=0.0):
    """A checked dense way from q_now to q_goal. Returns (steps [(arm, q)], description) or (None, reasons).
    lift_mm > 0: a tip that starts in the sponge first goes straight up that far (plan_lift_out)."""
    arms = {a: Arm(cfg, a) for a in q_now}
    theta = theta or {a: None for a in q_now}                      # None: each arm's held wrist
    start_q, lift, lift_desc = plan_lift_out(cfg, arms, q_now, theta, lift_mm)
    if start_q is None:
        return None, [lift_desc]
    start = pose_metrics(cfg, arms, start_q, theta)
    problem = start_problem(start)
    if problem:
        return None, [problem + (f" (after the lift: {lift_desc})" if lift else "")]
    reasons = []
    # BOTH ARMS TOGETHER first (user 2026-12-01: "make the knife and gripper move at the same time from home to start
    # and back"): each arm along its own tip line (or joint line), both advancing in step; every pose PAIR on the way is
    # checked like the one-arm-at-a-time ways below, which remain the fallback when the two would come too close
    moving = [a for a in ORDER if a in q_goal and a in start_q]
    if len(moving) == 2 and bool(cfg.safety.get("goto_together", False)):
        for method in ("cartesian", "joint"):
            paths, why = {}, None
            for a in moving:
                target = np.asarray(q_goal[a], float)
                path = (cartesian_path(arms[a], start_q[a], target, theta[a]) if method == "cartesian"
                        else joint_path(start_q[a], target))
                if path is None:
                    why = f"no smooth, singularity-safe IK along the {a} tip line"
                    break
                paths[a] = [np.asarray(start_q[a], float)] + densify(arms[a], start_q[a], path, theta[a])
            steps = []
            if not why:
                n = max(len(v) for v in paths.values()) - 1
                q = dict(start_q)
                for k in range(1, n + 1):
                    for a in moving:                              # the same fraction of each arm's own checked path
                        x = k / n * (len(paths[a]) - 1)
                        i = min(int(np.floor(x)), len(paths[a]) - 2) if len(paths[a]) > 1 else 0
                        q[a] = paths[a][i] + (paths[a][min(i + 1, len(paths[a]) - 1)] - paths[a][i]) * (x - i)
                    w = check_pose(cfg, arms, q, theta, start)
                    if w:
                        why = f"moving both arms together: {w}"
                        break
                    steps.append(("both", {a: q[a].copy() for a in moving}))
            desc = f"{method} path, both arms together"
            if not why:
                return lift + steps, lift_desc + desc
            reasons.append(f"{desc}: {why}")
    candidates = [(m, order, [(a, None) for a in order]) for m in ("cartesian", "joint") for order in (ORDER, ORDER[::-1])]
    for groups in itertools.permutations(range(len(JOINT_GROUPS))):         # fallback: joint groups one after the other
        for order in (ORDER, ORDER[::-1]):                       # (e.g. from a parked pose: wrist, elbow, then J1)
            candidates.append(("staged " + " > ".join(JOINT_GROUPS[g][0] for g in groups), order,
                               [(a, JOINT_GROUPS[g][1]) for g in groups for a in order]))
    for method, order, legs in candidates:
        q, steps, why = dict(start_q), [], None
        for a, joints in legs:
            if a not in q_goal:
                continue
            target = np.asarray(q_goal[a], float)
            if joints is not None:                               # staged: only this group moves to its goal
                target = q[a].copy()
                target[joints] = np.asarray(q_goal[a], float)[joints]
            path = (cartesian_path(arms[a], q[a], target, theta[a]) if method == "cartesian"
                    else joint_path(q[a], target))
            if path is None:
                why = f"no smooth, singularity-safe IK along the {a} tip line"
                break
            for qa in densify(arms[a], q[a], path, theta[a]):
                q[a] = qa
                w = check_pose(cfg, arms, q, theta, start)
                if w:
                    why = f"moving the {a} arm: {w}"
                    break
                steps.append((a, qa))
            if why:
                break
        desc = f"{method} path, {' then '.join(order)}"
        if not why:
            return lift + steps, lift_desc + desc
        if not method.startswith("staged"):
            reasons.append(f"{desc}: {why}")
    reasons.append("no staged joint-group order is clear either")
    return None, reasons


def distance_to(cfg, robot, q_goal):
    """Largest distance (mm) of a tip or shaft end from where it is at q_goal."""
    out = 0.0
    for a, qg in q_goal.items():
        arm = robot.arms[a]
        th = robot.theta(a)
        d = np.linalg.norm(_points(arm, np.array(robot.q[a], float), th) - _points(arm, np.asarray(qg, float), th), axis=1)
        out = max(out, float(d.max()))
    return out


def home_joints(cfg, arms=("right", "left")):
    """The home pose {arm: joints}: arms.<arm>.home_joints_deg (the raised home) when set, else the teleop start."""
    return {a: np.asarray(cfg.arms[a].get("home_joints_deg") or cfg.arms[a].start_joints_deg, float) for a in arms}


def goto_start(cfg, robot, q_goal, log=print, label="the plan start", lift_mm=0.0):
    """Slow move to q_goal along the checked dense path, streamed exactly as checked: per tick <= GOTO_JOINT_DEG_S/hz
    per joint and <= safety.hardware_speed_cap/hz at the tips and shaft ends (uniform scaling of the whole step)."""
    q_now = {a: np.array(robot.q[a], float) for a in q_goal}
    theta = {a: robot.theta(a) for a in q_goal}
    steps, info = plan_goto(cfg, q_now, q_goal, theta, lift_mm)
    home = home_joints(cfg, q_goal)
    if steps is None or info.startswith("staged") or " staged " in info:
        # 2026-11-30: rather than a staged swing-around, go over the RAISED home (arms.<arm>.home_joints_deg): e.g.
        # from nova2's teleop start straight up to it, then the plain way to the goal; both parts checked as usual
        s1, i1 = plan_goto(cfg, q_now, home, theta, lift_mm)
        s2, i2 = plan_goto(cfg, home, q_goal, theta) if s1 is not None else (None, None)
        if s1 is not None and s2 is not None and "staged" not in i1 and "staged" not in i2:
            steps, info = list(s1) + list(s2), f"over the raised home ({i1}; then {i2})"
    via = cfg.get("goto_via")
    if steps is None and via and label == "the plan start":
        # goto_via {arm: tip point} (2026-12-30, tube_cut: the knife's port moved, every way to its start dipped its
        # tip within 8 mm of the depth limit, limit 9): first to the via point (the other arms to their goal), then
        # on to the start; both parts checked as usual
        from .geometry import arm_offset
        qv = {a: np.asarray(q_goal[a], float) for a in q_goal}
        for a, x in dict(via).items():
            if a in q_goal:
                qa = Arm(cfg, a).ik(np.asarray(x, float) + arm_offset(cfg, a), np.asarray(q_goal[a], float), theta[a])
                if qa is None:
                    raise RuntimeError(f"move to {label} refused: no IK at the {a} via point {list(x)}")
                qv[a] = np.asarray(qa, float)
        s1, i1 = plan_goto(cfg, q_now, qv, theta, lift_mm)
        pre = []
        if s1 is None:                                       # (from nova2's teleop start: over the raised home first)
            s0, i0 = plan_goto(cfg, q_now, home, theta, lift_mm)
            if s0 is not None:
                s1, i1 = plan_goto(cfg, home, qv, theta)
                if s1 is not None:
                    pre, i1 = list(s0), f"over the raised home ({i0}; then {i1})"
        s2, i2 = plan_goto(cfg, qv, q_goal, theta) if s1 is not None else (None, None)
        if s1 is not None and s2 is not None:
            steps, info = pre + list(s1) + list(s2), f"over the via point {dict(via)} ({i1}; then {i2})"
        else:
            info = list(info) + [f"over the via point {dict(via)}: " + "; ".join(i1 if s1 is None else i2)]
    if steps is None:
        raise RuntimeError(f"move to {label} refused, no path is clear in the model:\n    " + "\n    ".join(info))
    hz = cfg.timing.stream_hz
    # safety.goto_tip_speed / goto_joint_deg_s (user 2026-12-01: home <-> start at the fast speed of 30 mm/s); before:
    # the hardware tip-speed cap and 5 deg/s per joint, which is what actually limited it
    tip_speed = min(float(cfg.safety.get("goto_tip_speed", cfg.safety.hardware_speed_cap)),
                    float(cfg.safety.hardware_speed_cap))             # (never above the run's own cap: go_home, first run)
    joint_speed = float(cfg.safety.get("goto_joint_deg_s", GOTO_JOINT_DEG_S))
    from . import jointspec
    if cfg.get("joint_limits"):     # (user 2026-12-30) the same bound as every SCOTS input: a constant speed per step
        joint_speed = min(joint_speed, jointspec.speed_bound(cfg))   # changes by <= 2 v_s per command: <= max_acc
    cap_mm, cap_deg = tip_speed / hz, joint_speed / hz
    log(f"  moving to {label}: {info} ({len(steps)} checked poses; <= {joint_speed:g} deg/s per joint, "
        f"<= {tip_speed:g} mm/s at the tips and shaft ends)")
    q_cmd = dict(q_now)
    t0, k = time.monotonic(), 0
    for a, target in steps:
        tg = {b: np.asarray(v, float) for b, v in target.items()} if a == "both" else {a: np.asarray(target, float)}
        n = 1
        for b, t_ in tg.items():                                # the slower arm sets the pace of the step
            arm = robot.arms[b]
            move = float(np.max(np.linalg.norm(_points(arm, t_, theta[b]) - _points(arm, q_cmd[b], theta[b]), axis=1)))
            n = max(n, int(np.ceil(max(move / cap_mm, np.max(np.abs(t_ - q_cmd[b])) / cap_deg))))
        q_from = {b: q_cmd[b] for b in tg}
        for i in range(1, n + 1):
            _live_checks(cfg, robot)
            for b, t_ in tg.items():
                q_cmd[b] = q_from[b] + (t_ - q_from[b]) * i / n     # the straight segment between two checked poses
                robot.servo_joints(b, q_cmd[b])
            k += 1
            sleep = t0 + k / hz - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)
    deadline = time.monotonic() + 5.0                 # let the arms settle on the last target
    err = np.inf
    while time.monotonic() < deadline:
        _live_checks(cfg, robot)
        err = distance_to(cfg, robot, q_goal)
        if err <= START_TOL_MM:
            log(f"  both arms at {label}")
            return
        time.sleep(0.02)
    robot.stop()
    raise RuntimeError(f"the arms did not settle at {label} ({err:.1f} mm off)")


# ------------------------------------------------------------------ reverse a real run (scripts/go_home.py --reverse)
# (2026-12-31, rope_cut online on the real arms: --home-after did not run, the knife stayed in the silicone at z 76 and
# no planned way home cleared every limit; user: "reverse the action i ran") the run's own ServoJ commands, played back
# from its last to its first: the arms go back through poses they were already driven through, at the speed they were
# driven, to where they stood before the run.
REVERSE_AT_END_DEG = 0.5      # each lab joint within this of the run's last command (nothing moved since)


def load_run_ticks(run_dir):
    """The run's ServoJ commands (servoj_commands.txt) as ticks: [(stamp, {arm: q after this tick})], both arms in
    every tick (an arm not commanded in a tick keeps its last target; before its first command: that command)."""
    with open(os.path.join(run_dir, "servoj_commands.txt")) as f:
        return ticks_from_sent([line.split(maxsplit=2) for line in f])


def ticks_from_sent(sent):
    """[(stamp, arm, "ServoJ(q1,...,q6,t=..)")] (HardwareRobot.sent, or the lines of servoj_commands.txt) as ticks."""
    rows = []
    for stamp, arm, cmd in sent:
        if not str(cmd).startswith("ServoJ("):
            continue
        q = np.array([float(v) for v in cmd[cmd.index("(") + 1:cmd.index(",t=")].split(",")])
        rows.append((float(stamp), arm, q))
    arms = sorted({a for _, a, _ in rows})
    q = {a: next(r[2] for r in rows if r[1] == a).copy() for a in arms}
    ticks = []
    for stamp, arm, qa in rows:
        if ticks and abs(ticks[-1][0] - stamp) < 0.005 and arm not in ticks[-1][2]:   # one 50 Hz tick
            ticks[-1][1][arm] = qa.copy()
            ticks[-1][2].add(arm)
            q[arm] = qa.copy()
            continue
        q[arm] = qa.copy()
        ticks.append((stamp, {a: v.copy() for a, v in q.items()}, {arm}))
    return [(t, q) for t, q, _ in ticks]


def plan_reverse(cfg, run_dir, q_lab):
    """(ticks to stream, start pose of the run, info) for playing run_dir back from its end, or raise (nothing sent).
    Refused unless: the run ended with 0 monitor failures, every lab joint is within REVERSE_AT_END_DEG of the run's
    last command, and no pose of the path is in contact in the model of this setup."""
    summary = os.path.join(run_dir, "summary.md")
    text = open(summary).read() if os.path.exists(summary) else ""
    if "- Monitor failures: 0" not in text:
        raise RuntimeError(f"reverse refused: {summary} does not report 0 monitor failures")
    ticks = load_run_ticks(run_dir)
    end = ticks[-1][1]
    rev, n_all = None, len(ticks)
    for a, qa in q_lab.items():
        if a not in end:
            raise RuntimeError(f"reverse refused: the run has no commands for the {a} arm")
        off = float(np.max(np.abs(np.asarray(qa, float) - end[a])))
        if off > REVERSE_AT_END_DEG:
            raise RuntimeError(f"reverse refused: the {a} arm is {off:.2f} deg from the run's last command (> "
                               f"{REVERSE_AT_END_DEG:g}): it moved since the run")
    rev, why = reverse_until_home(cfg, [q for _, q in reversed(ticks)])
    arms = {a: Arm(cfg, a) for a in end}
    worst = {}
    for q in rev[::5] + [rev[-1]]:
        theta = {a: arms[a].wrist(q[a]) for a in arms}
        for name, d in pose_metrics(cfg, arms, q, theta).items():
            worst[name] = min(worst.get(name, np.inf), d)
    # (the knife inside the cut material during the task: "above the sponge" is negative by design; how deep it may go
    # is the depth-limit entry, kept)
    contact = {k: v for k, v in worst.items() if not v > 0.0 and not k.endswith("above the sponge")}
    if contact:
        raise RuntimeError("reverse refused, a pose of the run is in contact in this setup's model: "
                           + ", ".join(f"{k} {v:.1f} mm" for k, v in contact.items()))
    near = sorted(worst.items(), key=lambda kv: kv[1])[:3]
    info = (f"{len(rev)} of {n_all} ticks of {os.path.basename(run_dir.rstrip('/'))} backwards ({why}); closest in "
            f"the model: " + ", ".join(f"{k} {v:.1f} mm" for k, v in near))
    return rev, rev[-1], info


REVERSE_TRY_EVERY = 25        # ticks (0.5 s of the run) between two tries of the checked move home


def reverse_until_home(cfg, rev):
    """(2026-12-31, user: "make the reverse much faster ... reverse until u reach a point that nova2 can easily go home
    from") rev (the run backwards) without the ticks where nothing moved, cut at the first pose (tried every
    REVERSE_TRY_EVERY ticks) the checked move home is clear from (plan_goto, every limit as usual); the whole of rev
    when none is. Returns (ticks, how far)."""
    moving = [rev[0]]
    for q in rev[1:]:
        if any(np.max(np.abs(q[a] - moving[-1][a])) > 1e-3 for a in q):
            moving.append(q)
    home = home_joints(cfg, list(rev[0]))
    for i in range(REVERSE_TRY_EVERY, len(moving), REVERSE_TRY_EVERY):
        steps, info = plan_goto(cfg, moving[i], home)
        if steps is not None and "staged" not in info:          # a direct way (not the slow joint-group staging)
            return moving[:i + 1], f"stops {i} moving ticks back, where the checked move home is clear"
    return moving, "all the way back to the run's start"


def home_by_reverse(cfg, robot, instr=None, open_arms=(), log=print):
    """--home-after when no planned way home is clear from where the task ended (2026-12-31, rope_cut): let go (the
    open_arms' jaws open), play this run's own commands backwards to where the arms stood before it, then the
    checked move home from there."""
    if instr is not None and open_arms:
        for a in open_arms:
            instr.set(a, jaw=100.0)
        log(f"  instruments: {', '.join(open_arms)} jaws open (letting go) ...")
        instr.wait_reached(10.0)
    ticks = ticks_from_sent(list(robot.sent))
    if not ticks:
        raise RuntimeError("home by reverse: no commands were sent in this run")
    rev, why = reverse_until_home(cfg, [q for _, q in reversed(ticks)])
    log(f"  back the way the run came: {why}")
    replay(cfg, robot, rev, log=log, label="the point the way home starts from")
    goto_start(cfg, robot, home_joints(cfg, list(ticks[0][1])), log=log, label="the home pose")


def replay(cfg, robot, ticks, log=print, label="the run's start"):
    """Stream ticks ({arm: q}) at timing.stream_hz, each step within the goto speed caps (else split), with the live
    checks of goto_start every tick."""
    hz = cfg.timing.stream_hz
    tip_speed = min(float(cfg.safety.get("goto_tip_speed", cfg.safety.hardware_speed_cap)),
                    float(cfg.safety.hardware_speed_cap))
    joint_speed = float(cfg.safety.get("goto_joint_deg_s", GOTO_JOINT_DEG_S))
    cap_mm, cap_deg = tip_speed / hz, joint_speed / hz
    arms = list(ticks[0])
    theta = {a: robot.theta(a) for a in arms}
    q_cmd = {a: np.array(robot.q[a], float) for a in arms}
    # at the caps, not the recorded pace: keep a recorded pose once the arms would move about one tick's cap to it (the
    # straight joint segment between two kept poses is within that of the recorded path), then split as usual
    kept, last = [], q_cmd
    for target in ticks:
        mm = max(float(np.max(np.linalg.norm(_points(robot.arms[a], target[a], theta[a])
                                             - _points(robot.arms[a], last[a], theta[a]), axis=1))) for a in arms)
        deg = max(float(np.max(np.abs(target[a] - last[a]))) for a in arms)
        if mm >= 0.9 * cap_mm or deg >= 0.9 * cap_deg:
            kept.append(target)
            last = target
    if not kept or any(np.max(np.abs(kept[-1][a] - ticks[-1][a])) > 0 for a in arms):
        kept.append(ticks[-1])
    ticks = kept
    log(f"  moving back to {label}: {len(ticks)} recorded poses backwards (<= {joint_speed:g} deg/s per joint, "
        f"<= {tip_speed:g} mm/s at the tips and shaft ends)")
    t0, k = time.monotonic(), 0
    for target in ticks:
        n = 1
        for a in arms:
            arm = robot.arms[a]
            move = float(np.max(np.linalg.norm(_points(arm, target[a], theta[a]) - _points(arm, q_cmd[a], theta[a]), axis=1)))
            n = max(n, int(np.ceil(max(move / cap_mm, np.max(np.abs(target[a] - q_cmd[a])) / cap_deg))))
        q_from = dict(q_cmd)
        for i in range(1, n + 1):
            _live_checks(cfg, robot)
            for a in arms:
                q_cmd[a] = q_from[a] + (target[a] - q_from[a]) * i / n
                robot.servo_joints(a, q_cmd[a])
            k += 1
            sleep = t0 + k / hz - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)
    deadline = time.monotonic() + 5.0
    err = np.inf
    while time.monotonic() < deadline:
        _live_checks(cfg, robot)
        err = distance_to(cfg, robot, ticks[-1])
        if err <= START_TOL_MM:
            log(f"  both arms at {label}")
            return
        time.sleep(0.02)
    robot.stop()
    raise RuntimeError(f"the arms did not settle at {label} ({err:.1f} mm off)")


def _live_checks(cfg, robot):
    for a in robot.arms:
        age = time.monotonic() - robot.stamp[a]
        pk = robot.packet[a]
        if not age <= cfg.timing.feedback_max_age or pk["mode"] not in (5, 7) or pk["error"] or not pk["enable"]:
            robot.stop()
            raise RuntimeError(f"move stopped: {a} feedback age {1000 * age:.0f} ms, mode {pk['mode']}, error {pk['error']}")
        if robot.motion_lost[a] or robot.stop_event.is_set():
            robot.stop()
            raise RuntimeError(f"move stopped: {a} motion connection lost or the robot was stopped")


# ------------------------------------------------------------------ nobody else on the arms (read-only checks)
CONFLICT_PROGRAMS = ("command_server", "teleop_bridge", "arm_teleop_bridge", "nova2_driver", "nova2_tui", "nova2_shell",
                     "go_teleop_start", "servo_probe", "keyboard_teleop", "console_publisher", "teleop.launch")
GRIPPER_NODES = ("right_gripper_node", "left_gripper_node")


def other_programs(ips, me=None):
    """(conflicts, warnings) before streaming to the arms at `ips`, from read-only `ps`, `ss` and `who`:
    conflicts: a connection to an arm's motion port (it takes ONE client: connecting would drop the other program),
               any teleop / driver / nova2-shell process (any user), instrument nodes of another user;
    warnings:  other logged-in users, other connections to the arms (feedback / dashboard readers)."""
    import getpass
    import subprocess
    me = me or getpass.getuser()
    conflicts, warnings = [], []
    ports = {"30003": "motion", "30004": "feedback", "29999": "dashboard"}
    try:
        ss = subprocess.run(["ss", "-tn", "state", "established"], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.TimeoutExpired) as e:
        ss = ""
        conflicts.append(f"cannot list network connections ({e})")
    for line in ss.splitlines():
        cols = line.split()
        if len(cols) < 4:
            continue
        peer = cols[-1] if ":" in cols[-1] else cols[3]
        host, _, port = peer.rpartition(":")
        if host in ips.values() and port in ports:
            arm = next(a for a, ip in ips.items() if ip == host)
            msg = f"a program is connected to the {arm} arm's {ports[port]} port ({host}:{port})"
            (conflicts if port == "30003" else warnings).append(msg)
    try:
        ps = subprocess.run(["ps", "-eo", "user:32,pid,args"], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.TimeoutExpired) as e:
        ps = ""
        conflicts.append(f"cannot list processes ({e})")
    for line in ps.splitlines()[1:]:
        parts = line.split(None, 2)
        if len(parts) < 3 or "ros2 run" in parts[2] and "/bin/ros2" in parts[2]:
            continue                                    # (the `ros2 run` wrapper; the program itself is listed too)
        user, pid, args = parts
        prog = next((p for p in CONFLICT_PROGRAMS if p in args), None)
        if prog:
            conflicts.append(f"{prog} is running (user {user}, pid {pid}): another program drives the arms")
        grip = next((g for g in GRIPPER_NODES if g in args), None)
        if grip and user != me:
            conflicts.append(f"{grip} of user {user} (pid {pid}) commands the instrument: start your own (runbook step 8)")
    try:
        who = subprocess.run(["who"], capture_output=True, text=True, timeout=5).stdout
        others = sorted({ln.split()[0] for ln in who.splitlines() if ln.split() and ln.split()[0] != me})
        if others:
            warnings.append(f"other users logged in on this PC: {', '.join(others)} (check with them before starting)")
    except (OSError, subprocess.TimeoutExpired):
        pass
    return conflicts, warnings

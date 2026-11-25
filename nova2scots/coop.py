"""
Collaborative two-arm planning (mode: coop): both arms move AT THE SAME TIME and choose their steps JOINTLY, as in the
Franka project's cooperative game (dual_franka_bridge_latest, mujoco_multi_franka_emergent_game_joint_obstacles_
compliant_rt/dual_franka_mujoco_di3d_rt.py + cooperative_multi_franka_game.py). No arm is a fixed leader; neither arm is
an obstacle the other is planned around once and for all.

Every planning step (cfg.timing.delta = 0.1 s, the safety controllers' own step):
  1. candidates per arm: the inputs its OWN SCOTS safety controller certifies at its tip (|u_i| <= coop.u_max),
     ranked by the distance of the next tip to that arm's current target; the best coop.candidates + "hold" (u = 0)
     when certified; each candidate's next joints (IK, seeded) and shaft
  2. the JOINT action pair (u_right, u_left) is chosen from the product of both candidate lists by one shared cost
     sum_i w_i |p_i + delta u_i - target_i| + effort |u_i|, the first (cheapest) pair whose next state keeps
     tip-tip >= the plan check's threshold + coop.tip_buffer and shaft-shaft >= shaft_min_distance + coop.shaft_buffer
     (and, while inside those buffers, does not make the closer of the two margins smaller)
  3. conflict -> right of way ELECTED, not fixed (Franka: peer_conflict_policy "closest-to-goal"): when the margin drops
     below coop.trigger, or the greedy pair (each arm's best) is not safe, the arm CLOSEST TO ITS GOAL (not yet there)
     leads; leader weight coop.leader_weight. Roles stay until the leader reaches its goal (Franka:
     peer_conflict_persist_until_leader_goal), then are released and re-elected on the next conflict
  4. the other arm makes way (Franka: synthesis-only peer clearance target): a temporary target coop.clear_step from
     its tip, in the direction (away from the leader, the arm's own side, up, down, front, back, and mixes) that keeps
     it farthest from the leader's straight corridor to its goal, inside its certified domain, reachable by IK; renewed
     when reached while the conflict lasts; released with the roles
  5. no safe pair -> both arms hold this step; coop.flip_after_s of holds -> the roles flip (Franka: re-elect after
     a proven-empty game); a goal reached is left again only to make way.

Every step is an input of the arm's own safety controller, so plan.check certifies the result like any plan (and
checks tips, shafts, keep-outs, joints again); the runtime then executes it on one shared plan clock.
"""

import numpy as np

from .arm import Arm
from .config import tip_error
from .geometry import arm_offset

ARMS = ("right", "left")
OTHER = {"right": "left", "left": "right"}
OWN_SIDE = {"right": np.array([-1.0, 0.0, 0.0]), "left": np.array([1.0, 0.0, 0.0])}   # toward its own base (world x)


def _unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else v * 0.0


def _seg_point(a, b, p):
    """Distance from point p to segment a-b."""
    ab = b - a
    t = 0.0 if ab @ ab < 1e-12 else float(np.clip((p - a) @ ab / (ab @ ab), 0.0, 1.0))
    return float(np.linalg.norm(a + t * ab - p))


class CoopPlanner:
    def __init__(self, cfg, task, controllers, log=print):
        self.cfg, self.task, self.log = cfg, task, log
        c = task.coop
        self.c = c
        self.dt = float(cfg.timing.delta)
        self.ctrl = controllers
        self.arm = {a: Arm(cfg, a) for a in ARMS}
        self.off = {a: arm_offset(cfg, a) for a in ARMS}
        self.start = {a: np.round(np.asarray(task[f"start_{a}"], float)) for a in ARMS}
        self.goal = {a: np.round(np.asarray(task[f"goal_{a}"], float)) for a in ARMS}
        self.tip_th = cfg.monitors.tip_separation_R + tip_error(cfg, "right") + tip_error(cfg, "left")
        self.shaft_th = float(cfg.monitors.shaft_min_distance)
        self.r = float(cfg.instrument.shaft_radius)

    # ------------------------------------------------------------------ geometry
    def shaft(self, a, q):
        tip, end = self.arm[a].shaft(q)
        return tip - self.off[a], end - self.off[a]

    def margins(self, p, s):
        from .monitors import segment_distance
        tip = float(np.linalg.norm(p["right"] - p["left"])) - self.tip_th - self.c.tip_buffer
        sh = segment_distance(*s["right"], *s["left"]) - 2 * self.r - self.shaft_th - self.c.shaft_buffer
        return tip, sh

    def candidates(self, a, p, q, target, at_goal_only):
        """[(u, p_next, q_next, shaft_next)] of arm a, best first; hold (u = 0) appended when certified."""
        safe = self.ctrl[a].safe_inputs(p + self.off[a])
        if not len(safe):
            raise RuntimeError(f"coop: {a} tip {p.tolist()} is outside its certified domain")
        safe = safe[np.all(np.abs(safe) <= self.c.u_max + 1e-9, axis=1)]
        if at_goal_only:                                          # parked at its goal and not asked to make way
            safe = safe[np.all(np.abs(safe) < 1e-9, axis=1)]
        nxt = p + self.dt * safe
        cost = np.linalg.norm(nxt - target, axis=1) + 1e-3 * np.linalg.norm(safe, axis=1)
        order = np.argsort(cost, kind="stable")
        picked = list(order[: int(self.c.candidates)])
        zero = np.where(np.all(np.abs(safe) < 1e-9, axis=1))[0]
        if len(zero) and zero[0] not in picked:
            picked.append(int(zero[0]))
        out = []
        for j in picked:
            u = safe[j]
            pn = np.round(p + self.dt * u, 6)
            if np.all(np.abs(u) < 1e-9):
                qn = q
            else:
                qn = self.arm[a].ik(pn + self.off[a], q)
                if qn is None or not self.arm[a].singularity_ok(qn):
                    continue
            out.append((u, pn, qn, self.shaft(a, qn)))
        return out

    def clearance_target(self, f, p, leader, avoid_dirs=()):
        """Make-way target of follower f: among directions (away from the leader, its own side, up, down, front,
        back and mixes) and distances (coop.clear_step x 1, 1.5, 2), the nearest target off the leader's straight
        corridor by the separation it needs; else the one farthest from it. Inside f's certified domain (1 cell of
        room), reachable by IK. avoid_dirs: directions that already stalled."""
        away = _unit(p[f] - p[leader])
        up, front = np.array([0.0, 0.0, 1.0]), np.array([0.0, -1.0, 0.0])
        dirs = [away, OWN_SIDE[f], up, -up, front, -front,
                _unit(away + up), _unit(away - up), _unit(away + front), _unit(away - front),
                _unit(OWN_SIDE[f] + up), _unit(OWN_SIDE[f] - up), _unit(OWN_SIDE[f] + front), _unit(OWN_SIDE[f] - front),
                _unit(front - up), _unit(-front - up)]
        a_, b_ = p[leader], self.goal[leader]
        need = self.tip_th + self.c.tip_buffer + self.c.trigger
        best, best_key = None, None
        for d in dirs:
            if np.linalg.norm(d) < 1e-9 or any(float(d @ v) > 0.9 for v in avoid_dirs):
                continue
            for k in (1.0, 1.5, 2.0):
                dist = k * self.c.clear_step
                tgt = np.round(p[f] + dist * d)
                room = np.all([self.ctrl[f].in_domain(tgt + self.off[f] + e) for e in
                               (np.zeros(3), *(s * self.ctrl[f].eta[i] * np.eye(3)[i] for i in range(3) for s in (-1, 1)))])
                if not room or self.arm[f].ik(tgt + self.off[f], self.arm[f].q_start) is None:
                    continue
                clear = _seg_point(a_, b_, tgt)
                key = (0, dist) if clear >= need else (1, -clear)          # clear enough: shortest; else: clearest
                if best_key is None or key < best_key:
                    best, best_key = (tgt, d), key
        return best if best is not None else (p[f].copy(), np.zeros(3))

    # ------------------------------------------------------------------ the game
    def plan(self, max_s=None):
        c, dt = self.c, self.dt
        max_steps = int(round(float(max_s or c.max_s) / dt))
        p = {a: self.start[a].copy() for a in ARMS}
        q = {a: self.arm[a].ik(p[a] + self.off[a], self.arm[a].q_start) for a in ARMS}
        for a in ARMS:
            if q[a] is None:
                raise RuntimeError(f"coop: no IK at the {a} start {p[a].tolist()}")
        s = {a: self.shaft(a, q[a]) for a in ARMS}
        qg = {a: self.arm[a].ik(self.goal[a] + self.off[a], self.arm[a].q_start) for a in ARMS}
        if any(v is None for v in qg.values()):
            raise RuntimeError("coop: no IK at a goal")
        m_goal = min(self.margins(self.goal, {a: self.shaft(a, qg[a]) for a in ARMS}))
        if m_goal < 0.0:
            raise RuntimeError(f"coop: the goals themselves are {-m_goal:.1f} mm inside the separation buffers")
        trigger = min(float(c.trigger), 0.5 * m_goal)          # the goal pose itself is no conflict
        nodes = {a: [p[a].copy()] for a in ARMS}
        us = {a: [] for a in ARMS}
        roles, clear_t, held, events = None, None, 0, []
        clear_d, stalled_dirs, still = None, [], 0
        self.trace, self.events = [], events
        leader_steps = {a: 0 for a in ARMS}
        both_moving = 0
        for k in range(max_steps):
            now = k * dt
            at_goal = {a: bool(np.allclose(p[a], self.goal[a])) for a in ARMS}
            if all(at_goal.values()):
                break
            m_tip, m_sh = self.margins(p, s)
            margin = min(m_tip, m_sh)
            # release the roles when the leader has arrived (Franka: persist until the leader's goal)
            if roles is not None and at_goal[roles[0]]:
                events.append({"t": round(now, 2), "event": "release", "leader": roles[0]})
                roles, clear_t, stalled_dirs = None, None, []
            targets = {a: self.goal[a] for a in ARMS}
            weights = {a: 1.0 for a in ARMS}

            def conflict():
                """Each arm's own best step together: unsafe, or closing in below the trigger band."""
                best = {}
                for a in ARMS:
                    cand = self.candidates(a, p[a], q[a], self.goal[a], at_goal[a])
                    if not cand:
                        return True
                    best[a] = cand[0]
                mt, ms = self.margins({a: best[a][1] for a in ARMS}, {a: best[a][3] for a in ARMS})
                g = min(mt, ms)
                return g < 0.0 or (g < trigger and g < margin - 1e-6)

            if roles is None and not all(at_goal.values()) and conflict():
                eligible = [a for a in ARMS if not at_goal[a]]
                lead = min(eligible, key=lambda a: float(np.linalg.norm(p[a] - self.goal[a])))
                roles, clear_t = (lead, OTHER[lead]), None
                events.append({"t": round(now, 2), "event": "elect", "leader": lead,
                               "rule": "closest to its goal",
                               "dist_to_goal": {a: round(float(np.linalg.norm(p[a] - self.goal[a])), 1) for a in ARMS},
                               "margin_mm": round(margin, 1)})
            if roles is not None:
                lead, fol = roles
                weights[lead] = float(c.leader_weight)
                if clear_t is None or (np.linalg.norm(p[fol] - clear_t) < 1.5 and margin < c.release):
                    clear_t, clear_d = self.clearance_target(fol, p, lead, stalled_dirs)
                    events.append({"t": round(now, 2), "event": "make_way", "arm": fol, "target": clear_t.tolist()})
                if margin >= c.release and self.past(p, lead, fol):
                    targets[fol] = self.goal[fol]                 # clear of the leader's corridor: head home again
                else:
                    targets[fol] = clear_t
            cand = {a: self.candidates(a, p[a], q[a], targets[a],
                                       at_goal[a] and not (roles is not None and roles[1] == a and targets[a] is not self.goal[a]))
                    for a in ARMS}
            pairs = []
            for cr in cand["right"]:
                for cl in cand["left"]:
                    cost = sum(weights[a] * float(np.linalg.norm(x[1] - targets[a])) + c.effort * float(np.linalg.norm(x[0]))
                               for a, x in (("right", cr), ("left", cl)))
                    pairs.append((cost, cr, cl))
            pairs.sort(key=lambda x: x[0])
            chosen = None
            for _, cr, cl in pairs[: int(c.pair_tests)]:
                mt, ms = self.margins({"right": cr[1], "left": cl[1]}, {"right": cr[3], "left": cl[3]})
                mn = min(mt, ms)
                if mn >= 0.0 or (mn >= margin - 1e-6 and margin < 0.0):
                    chosen = {"right": cr, "left": cl}
                    break
            if chosen is None:                                    # nobody may move safely: both hold
                held += 1
                chosen = {a: (np.zeros(3), p[a].copy(), q[a], s[a]) for a in ARMS}
                if roles is not None and held * dt >= c.flip_after_s:
                    events.append({"t": round(now, 2), "event": "flip", "leader": roles[1]})
                    roles, clear_t, held, stalled_dirs = (roles[1], roles[0]), None, 0, []
            else:
                held = 0
            self.trace.append((round(now, 1), {a: chosen[a][1].tolist() for a in ARMS}, roles,
                               {a: np.asarray(targets[a]).tolist() for a in ARMS}, round(m_tip, 1), round(m_sh, 1)))
            moving = [a for a in ARMS if np.any(np.abs(chosen[a][0]) > 1e-9)]
            both_moving += len(moving) == 2
            if roles is not None:
                leader_steps[roles[0]] += 1
            for a in ARMS:
                u, pn, qn, sn = chosen[a]
                us[a].append(u.copy())
                p[a], q[a], s[a] = pn, qn, sn
                nodes[a].append(pn.copy())
        else:
            raise RuntimeError(f"coop: the arms did not both reach their goals within {max_steps * dt:.0f} s "
                               f"(right at {p['right'].tolist()}, left at {p['left'].tolist()})")
        n = len(us["right"])
        t = np.arange(n + 1) * dt
        paths = {a: {"p": np.array(nodes[a]), "u": np.array(us[a]).reshape(-1, 3), "t": t} for a in ARMS}
        report = {"events": events, "steps": n, "duration_s": round(n * dt, 1),
                  "both_moving_s": round(both_moving * dt, 1),
                  "leader_s": {a: round(v * dt, 1) for a, v in leader_steps.items()},
                  "leaders_elected": [e["leader"] for e in events if e["event"] in ("elect", "flip")]}
        return paths, report

    def past(self, p, lead, fol):
        """The follower's straight way home no longer comes near the leader's straight corridor."""
        need = self.tip_th + self.c.tip_buffer
        a_, b_ = p[lead], self.goal[lead]
        for s in np.linspace(0.0, 1.0, 9):
            x = p[fol] + s * (self.goal[fol] - p[fol])
            if _seg_point(a_, b_, x) < need:
                return False
        return True


def coop_paths(cfg, task, log=print):
    from .synthesis import load_or_synthesize
    ctrls = {a: load_or_synthesize(cfg, a, log=log)[0] for a in ARMS}
    return CoopPlanner(cfg, task, ctrls, log).plan()

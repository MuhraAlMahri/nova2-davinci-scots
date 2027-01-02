"""
Collaborative two-arm planning (mode: coop) for EVERY task: both arms move at the same time and choose their steps
JOINTLY, as in the Franka project's cooperative game (dual_franka_bridge_latest, mujoco_multi_franka_emergent_game_joint_
obstacles_compliant_rt/dual_franka_mujoco_di3d_rt.py + cooperative_multi_franka_game.py). No arm is a fixed leader,
neither arm is planned around the other as an obstacle, and no arm waits on a script.

Each arm has its own ROUTE (nova2scots/routes.py builds it from the task section): target points with a speed, optional
straight-line tracking (cuts), a jaw opening, a dwell (jaws closing / opening), a CONTACT flag (pressing the sponge,
blade in the sponge: this arm makes way only by sliding back along its own straight cut) and an optional SYNC tag
(coop.planar: the whole task at one height). Sync tags are the
task's own order (Franka target point pacing / rendezvous): an arm at a tagged target point waits there until the other arm has
reached its target point with the same tag (e.g. "the gripper holds the sponge before the knife slices"). One-sided
orders (2026-12-19): an arm at a target point with `after` waits until the other arm has reached its point with that
`mark` (the other does not wait). Nothing else is ordered: who goes first, who waits and who steps aside is decided step
by step below.

Every planning step (cfg.timing.delta = 0.1 s, the safety controllers' own step):
  1. candidates per arm: the inputs its OWN SCOTS safety controller certifies at its tip, within the segment's speed,
     within coop.du_max of the previous input (acceleration limit), ranked by the distance of the next tip to that arm's current target (+ the distance off the line on a straight
     segment, at most 1 mm); the best coop.candidates + hold; each with its next joints (IK) and shaft
  2. the JOINT pair (u_right, u_left) is chosen from the product of the two lists by one shared cost
     sum_i w_i |p_i + delta u_i - target_i| + effort |u_i|: the cheapest pair whose next state keeps tip-tip and the
     shafts (each other, pole, camera, task obstacles) outside the plan check's thresholds + coop buffers (while inside
     the buffers: a pair that does not make the margin smaller)
  3. a conflict (each arm's own best step together would be unsafe, or close in below coop.trigger) ELECTS right of
     way (Franka peer_conflict_policy "closest-to-goal"; an arm that is waiting, at its target or done cannot lead):
     the moving arm closest to its target leads; an arm in contact leads over one that is not. Leader weight
     coop.leader_weight; the roles last until the leader reaches its target point
  4. the other arm makes way (Franka synthesis-only peer clearance target): a temporary target off the leader's
     corridor, inside its certified domain, reachable by IK; then back to its route. An arm in contact can make way
     only by sliding back along its own straight cut line (blade in the sponge); a pressing gripper cannot
  5. no safe pair -> both hold this step; coop.flip_after_s with nobody moving -> another way out, then the roles flip
     (Franka: re-elect after a proven-empty game)

Every step is an input of the arm's own safety controller, so plan.check certifies the result like any plan (and
checks tips, shafts, keep-outs, joints again); the runtime then executes both arms on one shared plan clock.
"""

import copy

import numpy as np

from . import tools
from . import clearance as clr
from .arm import Arm
from .config import tip_error
from .geometry import arm_offset

ARMS = ("right", "left")
OTHER = {"right": "left", "left": "right"}
OWN_SIDE = {"right": np.array([-1.0, 0.0, 0.0]), "left": np.array([1.0, 0.0, 0.0])}   # toward its own base (world x)
NAMES = {"right": "knife", "left": "gripper"}


def _unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else v * 0.0


def _seg_point(a, b, p):
    """Distance from point p to segment a-b."""
    ab = b - a
    t = 0.0 if ab @ ab < 1e-12 else float(np.clip((p - a) @ ab / (ab @ ab), 0.0, 1.0))
    return float(np.linalg.norm(a + t * ab - p))


def _seg_seg_many(P0, P1, Q0, Q1):
    """Distance between each segment P0[i]-P1[i] and the one segment Q0-Q1 (vectorized; sampled along both)."""
    t = np.linspace(0.0, 1.0, 9)
    P = P0[:, None, :] + (P1 - P0)[:, None, :] * t[None, :, None]              # (n, 9, 3)
    Q = Q0[None, :] + (Q1 - Q0)[None, :] * t[:, None]                         # (9, 3)
    a, b = np.asarray(Q0, float), np.asarray(Q1, float)
    ab = b - a
    # each P sample to the Q segment exactly, each Q sample to the P segments exactly
    tq = np.clip(((P - a) @ ab) / (ab @ ab), 0.0, 1.0)
    d1 = np.linalg.norm(P - (a + tq[..., None] * ab), axis=2).min(1)
    u = P1 - P0
    tp = np.clip(np.einsum("nkj,nj->nk", Q[None, :, :] - P0[:, None, :], u) / np.einsum("nj,nj->n", u, u)[:, None], 0.0, 1.0)
    d2 = np.linalg.norm(Q[None, :, :] - (P0[:, None, :] + tp[..., None] * u[:, None, :]), axis=2).min(1)
    return np.minimum(d1, d2)


class Params:
    def __init__(self, cfg, task):
        d = dict(cfg.get("coop_defaults") or {})
        d.update(dict(task.get("coop") or {}))
        self.__dict__.update(d)


class TargetPoint:
    def __init__(self, p, step=2.0, straight=False, jaw=None, dwell=0, sync=None, contact=False, keep=False,
                 mark=None, after=None, stroke=None, hold=None, leave=None, trail=None, piece=None,
                 cut=False, pull=False, entry=None):
        self.p = np.round(np.asarray(p, float))
        self.cut = bool(cut)                # (coop.block_keepout) a leg through the silicone: in, along the cut, out
        self.step, self.straight, self.jaw, self.dwell = float(step), bool(straight), jaw, int(dwell)
        self.sync, self.contact = sync, bool(contact)
        self.keep = bool(keep)              # work to do here (a sweep row): never skipped after making way
        # one-sided order (2026-12-19, wax_layers): reaching a point with `mark` records the tag (nothing waits); an
        # arm at a point with `after` waits there until the OTHER arm has reached its point marked with that tag
        self.mark, self.after = mark, after
        # SUPPORTED STROKES (2026-12-22, tube_cut: "the knife never cuts without the gripper holding"; no hand-set
        # waiting points). stroke = c on the knife's points of its cut c: it moves toward them only while the other arm
        # HOLDS (at a point with hold, jaws closed), else it stands where it is. leave = (kind, c, next hold) on the
        # gripper's hold: it stays until its next hold is clear of the knife (tools.gap >= threshold + coop.hold_clear
        # and in the relative SCOTS controller's domain, its way there certified past the stopped knife): kind "rest"
        # = clear of the rest of stroke c from where the knife is (once it has begun it); "done" = the knife has
        # finished stroke c (its way to the next hold is left to the pair controller).
        self.stroke, self.hold, self.leave = stroke, hold, leave
        # PULL (2026-12-31, tube_cut_free_end, user: "the cutting and pulling can happen together"): a stroke the other
        # arm need not hold for (it pulls the tube meanwhile): a cut for the silicone block's keep-out, no wait for a hold
        self.pull = bool(pull)
        # ENTRY (coop.block_keepout) on a cut's end point: how the knife gets to the cut's start in the silicone.
        # None: from straight above (the opening over the start); "back": along the cut's own line from behind its
        # start (a flat blade under the tube goes in through the block's face, at the cut's depth)
        self.entry = entry
        # TRAILING (2026-12-22, wax_layers: "no waiting points, SCOTS places the tools"): trail = (t, j, u_entry) on the
        # nozzle's points of piece j: it never gets ahead of the knife's blade along the cut direction t (it can clean
        # only what is cut). Its limit: the knife's tip along t while the knife is on piece j (its points with
        # piece = j); before that far enough behind u_entry (the blade's start) for the knife's way in, none once the knife is past piece j. Where it stands
        # meanwhile is the planner's (SCOTS keeps the tools >= 20 mm apart)
        self.trail, self.piece = trail, piece
        self.roll = None                    # (coop.edge_roll) the knife's instrument roll (deg) for the way to here
        self.roll_free = False              # (coop.edge_roll) a way in along the blade: it rolls while it moves
        self.blade = False                  # coop.blade: was a line segment; now only the blade-plane rule applies
        self.support = False                # coop.support: the gripper's supporting hold (it may give it up, see below)
        self.pass_tol = 0.0                 # (2026-12-31, SCOTS with memory) a point only passed through (rope_cut's
                                            # grasp.approach_via): arrived within this many mm per axis (online)


class Field:
    """Cost-to-go to a target over one arm's CERTIFIED cells (its safety controller's domain, sampled every
    coop.field_stride cells), avoiding the OTHER arm's current tip and shaft (Franka: each arm's reach controller is
    re-synthesized with the peer's current body as obstacles). The tool orientation is held, so a shaft is its tip plus
    a constant vector: the tip-tip and shaft-shaft distances of every cell are vectorized. Dijkstra over the
    26-neighbour graph (scipy)."""

    def __init__(self, ctrl, offset, stride):
        from scipy import sparse
        k = np.stack(np.unravel_index(np.arange(len(ctrl.domain)), ctrl.steps, order="F"), axis=1)
        keep = ctrl.domain & np.all(k % stride == 0, axis=1)
        self.k = k[keep] // stride
        self.x = ctrl.lb + k[keep] * ctrl.eta - offset             # cell centres, world frame
        self.h = float(ctrl.eta[0] * stride)
        shape = self.k.max(0) + 1
        index = -np.ones(int(np.prod(shape)), np.int64)
        flat = np.ravel_multi_index(self.k.T, shape)
        index[flat] = np.arange(len(flat))
        rows, cols, w = [], [], []
        for d in np.array([[a, b, c] for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) != (0, 0, 0)]):
            nb = self.k + d
            ok = np.all((nb >= 0) & (nb < shape), axis=1)
            j = -np.ones(len(nb), np.int64)
            j[ok] = index[np.ravel_multi_index(nb[ok].T, shape)]
            good = j >= 0
            rows.append(np.where(good)[0]), cols.append(j[good]), w.append(np.full(good.sum(), self.h * np.linalg.norm(d)))
        self.G = sparse.csr_matrix((np.concatenate(w), (np.concatenate(rows), np.concatenate(cols))),
                                   shape=(len(self.x), len(self.x)))
        self.shape, self.index = shape, index
        self.cost = None

    def nearest(self, pts):
        """Index of the nearest sampled cell (None if outside the sampled grid)."""
        from scipy.spatial import cKDTree
        if not hasattr(self, "_tree"):
            self._tree = cKDTree(self.x)
        d, i = self._tree.query(np.atleast_2d(pts))
        return i, d

    def solve(self, target, free):
        from scipy.sparse.csgraph import dijkstra
        idx = np.where(free)[0]
        sub = self.G[idx][:, idx]
        ti, _ = self.nearest(target)
        dist_all = np.full(len(self.x), np.inf)
        if not free[ti[0]]:                                         # target cell blocked: from the nearest free cell
            if not len(idx):
                self.cost = dist_all
                return
            d = np.linalg.norm(self.x[idx] - target, axis=1)
            src = int(np.argmin(d))
        else:
            src = int(np.searchsorted(idx, ti[0]))
        dist_all[idx] = dijkstra(sub, indices=src, directed=False)
        self.cost = dist_all
        self.target = np.asarray(target, float)

    def value(self, pts):
        """Cost-to-go of points: over the sampled cells around each (within 2 cells), the least cost of a cell plus
        the way to it. (2026-12-22: was the nearest cell's cost + the way to it. Then from rest, where an arm may only
        speed up to 1 mm steps, every step inside its 5 mm cell looked worse than standing: the gripper in tube_cut
        stood still in a dip of the field)"""
        pts = np.atleast_2d(pts)
        if not hasattr(self, "_tree"):
            self.nearest(pts[:1])
        d, i = self._tree.query(pts, k=27, distance_upper_bound=2.0 * self.h + 1e-6)
        ok = np.isfinite(d)
        c = np.where(ok, self.cost[np.where(ok, i, 0)] + np.where(ok, d, 0.0), np.inf)
        return c.min(axis=1) + 1e-3 * np.linalg.norm(pts - self.target, axis=1)


class Route:
    """One arm's progress along its target points."""

    def __init__(self, start, wps, jaw0=0.0):
        self.wps = list(wps)
        self.i, self.dwelt, self.reached = 0, 0, set()
        self.seg_from = np.round(np.asarray(start, float))
        self.start = self.seg_from.copy()                 # where the arm waits (pairs: scots: it makes way back there)
        self.jaw_prev = self.jaw = float(jaw0)
        self.roll, self.roll_held = 0.0, 0                # (coop.edge_roll) the instrument roll now, steps held there

    @property
    def done(self):
        return self.i >= len(self.wps)

    @property
    def wp(self):
        return None if self.done else self.wps[self.i]

    def target(self, p):
        return p.copy() if self.done else self.wp.p


class CoopPlanner:
    joint_shared = None         # pairs: joint, online (nova2scots/online.py): one JointReach with its prebuilt tables
    def __init__(self, cfg, task, controllers, routes, log=print):
        """routes: {arm: (start, [TargetPoint, ...], jaw at the start)}"""
        self.cfg, self.task, self.log = cfg, task, log
        self.c = Params(cfg, task)
        self.dt = float(cfg.timing.delta)
        self.tol = float(getattr(self.c, "target_tol", 0) or 0)     # (online: the target boxes, see near, at_wp)
        self.stay_tol = float(getattr(self.c, "stay_tol", 0) or 0.5 * float(cfg.grid.eta_x))
        self._arrived = {}
        self.ctrl = controllers
        self.arm = {a: Arm(cfg, a) for a in ARMS}
        self.off = {a: arm_offset(cfg, a) for a in ARMS}
        self.R = {a: Route(*routes[a]) for a in ARMS}
        self.edge_log = {}
        if getattr(self.c, "edge_roll", False):
            self._edge_rolls()
        self.tip_th = tools.threshold(cfg)                    # 2026-11-30: the instruments' real shapes (tools.py)
        # coop.pairs = "scots" (user 2026-12-18: "joint safety on relative position. SCOTS certifies and chooses the
        # moves. Only if the robots get stuck, the right of way rule steps in to choose the robot closest to its goal
        # to go first"): every pair of moves must be an allowed input of the SCOTS safety controller on the tips'
        # relative position (nova2scots/relative.py: the instruments kept tools.threshold + coop.tip_buffer apart),
        # besides each arm's own safety / reach controller; the tool-gap margin and the conflict election are not used.
        # Right of way only when nobody has moved for coop.flip_after_s (the stall rule below).
        self.rel = self.joint = self.zrel = None
        if getattr(self.c, "pairs", None) in ("scots", "joint"):
            from . import relative
            gmin, reta = self.tip_th + float(self.c.tip_buffer), float(getattr(self.c, "rel_eta", 2.5) or 2.5)
            if getattr(self.c, "shaft_zones", False):
                # (coop.shaft_zones, user 2026-12-28: the shafts' real positions, pure SCOTS, real time) a relative
                # SCOTS controller per zone of the right tip, from the instruments' real chains (zoned.py); the one
                # relative controller below then only ranks (the cells some zone certifies), the zones certify
                from . import zoned
                from .chains import Chains
                self.zrel = zoned.ZonedRelative(
                    cfg, gmin, reta, controllers, self.off, Chains(cfg, self.arm),
                    zone_mm=float(getattr(self.c, "shaft_zone_mm", 10.0) or 10.0),
                    lip=tuple(getattr(self.c, "shaft_zone_lip", None) or (1.0, 1.1)),
                    hmin=float(getattr(self.c, "shaft_zone_leaf", 1.0) or 1.0),
                    threads=int(getattr(self.c, "shaft_zone_threads", 8) or 8),
                    overlap=float(getattr(self.c, "shaft_zone_overlap", 1.0) or 1.0), log=log)
                self.rel = relative.load_or_synthesize(cfg, gmin, reta, log=log, unsafe=~self.zrel.union_domain(),
                                                       tag="zones:" + self.zrel.path.stem)
            else:
                self.rel = relative.load_or_synthesize(cfg, gmin, reta, log=log)
            self.rel_stats = {"pairs_certified": 0, "pairs_refused": 0}
        # coop.pairs = "joint" (user 2026-12-24: "both their targets should be in the specs file and the relative safety
        # distance between them should also be in the specs file"; the arms collaborate, leader / follower only when
        # stuck): ONE joint move per step from the SCOTS reach controllers on the tips' middle and gap (joint.py), of
        # the joint moves every SCOTS safety controller certifies (each arm's, the relative one). No pair ranking
        if getattr(self.c, "pairs", None) == "joint":
            from . import joint
            if CoopPlanner.joint_shared is not None:     # (online: the reach tables built once at startup, joint.py)
                self.joint = CoopPlanner.joint_shared
                self.joint.reset_stats()
            else:
                self.joint = joint.JointReach(cfg, self.rel, controllers, self.off,
                                              T=float(getattr(self.c, "joint_T", 0.7) or 0.7), log=log,
                                              w=float(getattr(self.c, "joint_w", 0) or 0),
                                              half=int(getattr(self.c, "joint_half", 1) or 1),
                                              gap_half=int(getattr(self.c, "joint_gap_half", 0) or 0),
                                              w_own=getattr(self.c, "joint_w_own", None),
                                              own_half=getattr(self.c, "joint_own_half", None))
        self.shaft_th = float(cfg.monitors.shaft_min_distance)
        # user 2026-12-22: SCOTS keeps the clearances by itself; the runtime monitors are only the backup. The planner
        # does not call the monitors: from the limits above (the task's spec, also checked by the monitors) it keeps
        # its OWN stopping budget, from the robot model the controllers are synthesized on (clearance.delay_spread:
        # 2 w_max tau, clearance.braking: v^2 / 2 b_decel) at the speed each pair of moves is planned with.
        # coop.stop_clear: false = the limits + the fixed coop buffers alone (the old planner)
        self.obst_more = max(0.0, float(cfg.monitors.get("obstacle_min_distance", 0.0)) - self.shaft_th)
        self.stop_clear = bool(getattr(self.c, "stop_clear", True))
        # user 2026-12-22: room for the arm being off its planned path (drift). The plan follower u = v_ref + gain (p_ref
        # - p) under the model's tracking error |w| <= w_max per axis keeps the tip within w_max / gain of the plan
        # (8 / 2 = 4 mm); coop.drift overrides it. In the planner's eyes the camera, the pole, the plate and the
        # obstacles are that much bigger (coop.drift_obstacles, option A), and the two tools, which may both drift,
        # need twice that between them (coop.drift_tools, option B). The limits themselves (and the monitors) are
        # unchanged: this is the planner's own room, so the drift never reaches them.
        ex = task.get("execute") or {}
        d0 = float(cfg.model.w_max) / float(ex.get("gain", 2.0))
        dr = getattr(self.c, "drift", None)
        self.drift = (d0 if dr is None else float(dr)) if self.stop_clear else 0.0
        self.drift_obst = self.drift if bool(getattr(self.c, "drift_obstacles", True)) else 0.0
        # (2026-12-22 sims: B made the tube unplannable, the gripper cannot pass the knife with 8 mm more between the
        # tools, and the wax 100 s slower; so B is off unless a setup asks for it, coop.drift_tools: true)
        # (a number = the room between the tools in mm, e.g. 2 for the drift measured on the real arms, not the bound)
        dt_ = getattr(self.c, "drift_tools", False)
        self.drift_tool = ((float(dt_) if not isinstance(dt_, bool) else 2.0 * self.drift) if dt_ else 0.0) \
            if self.stop_clear else 0.0
        self.r_shaft = float(cfg.instrument.shaft_radius)
        stride = int(getattr(self.c, "field_stride", 0) or 0)
        self.fields = {a: Field(controllers[a], self.off[a], stride) for a in ARMS} if stride else None
        self.field_key = {a: None for a in ARMS}
        # BLADE (user 2026-11-27: "SCOTS should figure out the cut is a line on its own"): coop.blade = true -> the
        # knife's cuts are NOT given as lines. Its only rule in the sponge is physical: a blade in the material moves
        # within its own plane (the plane it entered on, within coop.blade_tol mm; its normal = the blade's thin axis
        # x4 in the world, from the held wrist and the tool tilt). The path inside that plane is the planner's own
        # (certified inputs, ranked toward the cut's end point).
        self.blade_n = {a: None for a in ARMS}
        self.anchor = {a: None for a in ARMS}
        self.blade_tol = float(getattr(self.c, "blade_tol", 1.0) or 1.0)
        if getattr(self.c, "blade", False):
            for a in ARMS:
                for w in self.R[a].wps:                           # no hard-coded lines for EITHER arm: every former
                    w.blade, w.straight = w.straight, False       # line segment is just a target (at its speed cap)
                if cfg.arms[a].get("instrument") != "knife":
                    continue
                A = self.arm[a]
                R = A.R_yaw @ A.R_flange @ A.T_tcp()[:3, :3]
                self.blade_n[a] = R[:, 0] / np.linalg.norm(R[:, 0])
        # SUPPORT (T10, user 2026-11-27: "the gripper changing positions should happen on its own as a result of the
        # collaboration"): coop.support = true -> nothing about the hand-off is scripted. The gripper's goal is to
        # press the sponge while the knife cuts. When the knife's next few mm would bring the two too close, the
        # knife gets the right of way and the gripper lets go; it then looks for a spot on the sponge top that stays
        # clear of the knife for a useful stretch of the cut ahead. If there is one the knife waits for that support,
        # else the knife cuts on alone and the gripper keeps looking (support_step, best_spot).
        self.step_mm = float(self.c.u_max) * self.dt         # mm per step at the planner's speed
        # (2026-12-24) the stopping budget at the speed the tips can RUN at: the plan is under the hardware cap so
        # playback can catch up, and while catching up a tip moves up to the cap
        self.v_run = max(float(self.c.u_max), float(self.cfg.safety.hardware_speed_cap))
        # (the reach controllers are synthesized by pFaces; without it the moves come from the safety controllers alone,
        # ranked by distance to the target: report Table 6 compares the two)
        from .synthesis import pfaces_available
        self.reach_on = bool(getattr(self.c, "reach", False)) and pfaces_available()
        self.reach_stats = [0, 0, 0]                          # candidate sets taken from the reach controller / not /
                                                              # not because none of its moves went around the other arm
        self.sup = None
        if getattr(self.c, "support", False):
            g = next(a for a in ARMS if cfg.arms[a].get("instrument") != "knife")
            first = next((w for w in self.R[g].wps if w.support), None)
            if first is not None:
                self.sup = {"arm": g, "mode": "hold", "tag": next(w.sync for w in self.R[g].wps if w.support),
                            "prefer": first.p.copy(), "z": float(first.p[2]), "n": 0, "last": None, "spots": None,
                            "out": any(w.sync == "out" for w in self.R[g].wps),    # it presses until the knife is out
                            # the knife's cut strokes in order (sync tags of the gripper's supporting holds): the way
                            # in, and the way back through the sponge when the route has one ("back")
                            "tags": [w.sync for w in self.R[g].wps if w.support],
                            "hover": float(cfg.task.sponge.top_z) + float(getattr(self.c, "support_hover", 15.0))}
        sp = cfg.task.sponge
        c, h = np.asarray(sp.center_xy, float), np.asarray(sp.size_xy, float) / 2
        self.sponge_lo = np.array([c[0] - h[0], c[1] - h[1], float(sp.top_z) - float(sp.thickness)])
        self.sponge_hi = np.array([c[0] + h[0], c[1] + h[1], float(sp.top_z)])
        # the gripper comes down on a press SLOWLY over the last press_from mm (coop.support_press_speed, T11). Real
        # arms 2026-12-01: plunging at 30 mm/s to a press 3 mm above the floor of its certified region, the predicted
        # tip went through that floor and the safety layer lifted the gripper off the sponge
        v = getattr(self.c, "support_press_speed", None)
        self.press_step = min(self.step_mm, float(v) * self.dt) if v else self.step_mm
        self.press_from = 6.0
        if self.sup is not None:
            g, k = self.sup["arm"], OTHER[self.sup["arm"]]
            wg = self.R[g].wps
            i = next(i for i, w in enumerate(wg) if w.contact)
            if self.press_step < self.step_mm and i > 0 and wg[i - 1].p[2] > wg[i].p[2] + self.press_from + 0.5:
                wg.insert(i, TargetPoint(wg[i].p + [0.0, 0.0, self.press_from], wg[i].step))
                wg[i + 1].step = self.press_step
            self.exit_dir = None
            if self.blade_n[k] is not None:                       # the way out of the sponge along the blade
                wk = self.R[k].wps
                j = next(i for i, w in enumerate(wk) if w.sync in self.sup["tags"])
                self.exit_dir = _unit(np.cross(self.blade_n[k], wk[j].p - wk[j - 1].p))
                self.exit_dir = self.exit_dir if self.exit_dir[2] > 0 else -self.exit_dir
            if self.sup["out"] and self.blade_n[k] is not None:
                # the knife's way OUT of the sponge (routes: sync "out", straight up) becomes a slide back along its
                # own blade until the tip is 3 mm over the sponge top, then up: straight up is not in the blade's plane
                wk = self.R[k].wps
                j = next(i for i, w in enumerate(wk) if w.sync == "out")
                self.exit_dir = _unit(np.cross(self.blade_n[k], wk[j - 1].p - wk[j - 2].p))
                self.exit_dir = self.exit_dir if self.exit_dir[2] > 0 else -self.exit_dir
                up = TargetPoint(self.exit_point(wk[j - 1].p), wk[j].step)
                up.p[2] = wk[j].p[2]
                wk[j].p = self.exit_point(wk[j - 1].p)
                wk.insert(j + 1, up)

        self.blk = None
        if getattr(self.c, "block_keepout", False):
            self._blk_setup()
        self.chains = None
        if getattr(self.c, "shaft_keepout", False):
            # 2026-12-28 (user: "make sure shafts are also checked against obstacles and against the shaft of the
            # other robot"): the whole instruments (nova2scots/chains.py), each arm's in its own reach table and moves,
            # the two together on the joint pairs
            from .chains import Chains
            self.chains = Chains(self.cfg, self.arm)
            self.chains.work_min = float(getattr(self.c, "work_min_distance", 0.0) or 0.0)
            if self.blk is not None:
                self.chains.add_block(self.blk["lo"], self.blk["hi"], self.blk["tube"], self.blk["knife"])
            if self.joint is not None:          # its cells at startup (~10 s an arm; in the run they held a step 19 s)
                for a in ARMS:
                    self.chain_avoid(a)
        self.wax = None
        lay = task.get("layers") or {}
        if lay.get("wax_solid", False) and self.cfg.task.get("wax"):
            self._wax_setup(lay)

    # ------------------------------------------------------------------ the silicone block (coop.block_keepout)
    def _blk_setup(self):
        """coop.block_keepout (tube_cut, user 2026-12-26: "treat the silicone as a keep-out"): the block is solid for
        both tips, in the arm's OWN reach table (an avoid set per state) and for its moves (none into it from outside).
        The knife's target points stay the cuts' starts and ends (user: "just directly have 1 start and 1 end"). On a
        cut (its supported stroke) the block is free above the cut depth (the way is SCOTS's), the silicone below it
        stays solid. Off a cut, and when the knife makes way in the middle of one, only the slots it has cut are free
        (the vertical plane over each cut, as far as it got), and, on its way to a cut's start, the opening straight
        above that start (coop.entry_r): the start lies in the silicone, there is no other way to it."""
        knife = next((a for a in ARMS if any(w.stroke is not None and w.contact for w in self.R[a].wps)), None)
        if knife is None:
            raise ValueError("coop.block_keepout: no cuts (the knife's supported strokes)")
        r = self.R[knife]
        legs = {}
        for n, w in enumerate(r.wps):
            if w.stroke is not None and w.contact and n:
                w.cut = True
                legs[n] = (np.asarray(r.wps[n - 1].p, float), np.asarray(w.p, float))
        rb = self.cfg.task.rope_box                 # the silicone block (task.rope_box: center_xy, size_xy, z)
        c, h = np.asarray(rb.center_xy, float), np.asarray(rb.size_xy, float) / 2
        self.blk = {"knife": knife, "legs": legs,
                    "lo": np.array([c[0] - h[0], c[1] - h[1], float(rb.z[0])]),
                    "hi": np.array([c[0] + h[0], c[1] + h[1], float(rb.z[1])]), "prog": {n: 0.0 for n in legs},
                    "z_cut": min(float(b[2]) for _, b in legs.values()),
                    "m": float(getattr(self.c, "block_margin", 0.0)), "r": float(getattr(self.c, "slot_r", 1.5)),
                    "below": float(getattr(self.c, "cut_below", 1.0)), "yield": False,
                    "entry_r": float(getattr(self.c, "entry_r", 4.0)),
                    "inside_steps": {a: 0 for a in ARMS}, "tube": None}
        tb = self.cfg.task.get("tube")
        if getattr(self.c, "tube_keepout", False) and tb:
            # 2026-12-28 (user: "the tube is keep out for the knife"): the tube lying on the block (task.tube: its two
            # ends' xy, its axis height z, radius) is solid for the knife all along, a cylinder of radius + margin;
            # the gripper holds it (not solid for it)
            e0, e1 = (np.array([*map(float, xy), float(tb.z)]) for xy in tb.ends)
            self.blk["tube"] = (e0, e1, float(tb.radius) + float(getattr(self.c, "tube_margin", 0.0)))

    def blk_state(self):
        """(legs finished, the leg the knife is on or None, making way in it): what of the block is free."""
        B, rk = self.blk, self.R[self.blk["knife"]]
        done = sum(1 for n in B["legs"] if rk.done or rk.i > n)
        on = None if rk.done or rk.i not in B["legs"] else rk.i
        if on is not None and not B["yield"]:                      # how far it got along its leg
            frm, to = B["legs"][on]
            e = (to - frm) / max(float(np.linalg.norm(to - frm)), 1e-9)
            B["prog"][on] = max(B["prog"][on], float((self.p_now[B["knife"]] - frm) @ e))
        return done, on, bool(B["yield"]) and on is not None

    def blk_hit(self, a, pts, shrink=0.0):
        """Which of arm a's tip positions pts are in the solid silicone (see _blk_setup). shrink (the table's cells):
        the solid smaller, the slots wider by it."""
        B = self.blk
        X = np.atleast_2d(np.asarray(pts, float))
        m = B["m"] - float(shrink)
        inside = np.all((X >= B["lo"] - m) & (X <= B["hi"] + m), axis=1)
        if a != B["knife"]:
            return inside
        # (2026-12-29) for the knife the block's outer faces GROW by the half cell in the table (the slots and the
        # openings, the only ways in, stay wider by it: vertical columns free all the way up): shrunk, the table led
        # it along the block's top layer and back face, which the exact check refused (lift_hold, cut A's end)
        inside = np.all((X >= B["lo"] - B["m"] - float(shrink)) & (X <= B["hi"] + B["m"] + float(shrink)), axis=1)
        tube = np.zeros(len(X), bool)
        if B["tube"] is not None:                                   # the tube: solid for the knife all along
            e0, e1, rad = B["tube"]
            ab = e1 - e0
            t = np.clip(((X - e0) @ ab) / float(ab @ ab), 0.0, 1.0)
            # (2026-12-29) in the own table's mask the tube GROWS by the half cell (shrink): shrunk, the table led the
            # knife around the tube's back end where the exact check (no shrink) refused every step (tube_cut
            # lift_hold, stuck at 49.9 s at cut A's end); the slots need the wider cells, the tube does not
            tube = np.linalg.norm(X - (e0 + t[:, None] * ab), axis=1) < rad + float(shrink)
        done, on, giving = self.blk_state()
        if on is not None and not giving:
            return (inside & (X[:, 2] < B["z_cut"] - B["below"] - float(shrink))) | tube
        free = np.zeros(len(X), bool)
        for n, (frm, to) in B["legs"].items():
            full = self.R[a].done or self.R[a].i > n
            if not full and self.R[a].i == n - 1 and self.R[a].wps[n].entry == "back":
                # on its way to this cut's start, along the cut's line from behind it (TargetPoint.entry)
                e = (to - frm) / max(float(np.linalg.norm(to - frm)), 1e-9)
                along = (X - frm) @ e
                off = np.linalg.norm(X - frm - along[:, None] * e, axis=1)
                free |= (along <= B["r"] + float(shrink)) & (off <= B["entry_r"] + float(shrink))   # (as the opening's
                #                                                         depth: the slot radius, the half cell)
            elif not full and self.R[a].i == n - 1:                 # on its way to this cut's start: the opening
                free |= (np.linalg.norm(X[:, :2] - frm[:2], axis=1) <= B["entry_r"] + float(shrink)) & \
                    (X[:, 2] >= frm[2] - B["r"] - float(shrink))                                        # above it
            if not full and n != on:
                continue
            L = float(np.linalg.norm(to - frm))
            e = (to - frm) / max(L, 1e-9)
            end = frm + e * (L if full else min(max(B["prog"][n], 0.0), L))
            ab = (end - frm)[:2]
            t = np.clip(((X[:, :2] - frm[:2]) @ ab) / max(float(ab @ ab), 1e-9), 0.0, 1.0)
            dxy = np.linalg.norm(X[:, :2] - (frm[:2] + t[:, None] * ab), axis=1)
            rr = B["r"] + float(shrink)
            free |= (dxy <= rr) & (X[:, 2] >= min(frm[2], end[2]) - rr)
        return (inside & ~free) | tube

    def blk_avoid(self, a):
        """(name of the block's state, the cells of arm a's own grid in the solid silicone)."""
        B = self.blk
        if a != B["knife"]:
            name = "blk"
        else:
            done, on, giving = self.blk_state()
            name = f"blk{done}" + ("" if on is None else f"g{on}_{int(B['prog'][on] // 5)}" if giving else "cut")
            # (2026-12-29) the opening above a cut's start is free only on the knife's way to it (blk_hit: i == leg
            # - 1): in the name, else a mask cached one target point earlier (tube_cut lift_hold: the knife waiting
            # at its start) kept the opening solid and the knife stood above cut A's start
            rk = self.R[a]
            if on is None and not rk.done and rk.i + 1 in B["legs"]:
                name += f"o{rk.i + 1}"
        key = (a, name)
        if key not in self.joint.masks:
            G = self.joint.own[a]
            idx = np.stack(np.meshgrid(*[np.arange(n) for n in G.steps], indexing="ij"), axis=-1).reshape(-1, 3)
            self.joint.masks[key] = self.blk_hit(a, G.lb + idx * G.eta - self.off[a],
                                                 shrink=0.5 * float(np.max(G.eta))).reshape(tuple(G.steps))
        return name, self.joint.masks[key]

    def solid_avoid(self, a):
        """The avoid set of arm a's own reach table for the task's solid material (and, coop.shaft_keepout, where its
        instrument would touch the setup): (name, mask) or None."""
        if self.joint is None:
            return None
        base = self.blk_avoid(a) if self.blk is not None else self.wax_avoid(a)
        ch = self.chain_avoid(a)
        if ch is None:
            return base
        if base is None:
            return ch
        key = (a, base[0] + "+" + ch[0])
        if key not in self.joint.masks:
            self.joint.masks[key] = base[1] | ch[1]
        return key[1], self.joint.masks[key]

    def chain_avoid(self, a):
        """(coop.shaft_keepout) the cells of arm a's own grid where its instrument (nova2scots/chains.py) is closer to
        the setup than its limits, with the cell's half diagonal more (the instrument pivots about its port: a point on
        it moves at most as far as the tip inside the cell between tip and port, twice that out to the housing)."""
        if self.chains is None:
            return None
        key = (a, "chainh%g" % self.chains.work_min + ("b" if self.chains.blade.get(a) else ""))
        if key not in self.joint.masks:
            G = self.joint.own[a]
            idx = np.stack(np.meshgrid(*[np.arange(n) for n in G.steps], indexing="ij"), axis=-1).reshape(-1, 3)
            X = G.lb + idx * G.eta - self.off[a]
            half = 0.5 * float(np.linalg.norm(G.eta))
            ok = np.ones(len(X), bool)
            for i in range(0, len(X), 20000):
                s, w = self.chains.obstacle_gap(a, X[i:i + 20000])
                ok[i:i + 20000] = (s >= self.chains.setup_min + 2.0 * half) & (w >= self.chains.work_min + half) & \
                    (self.chains.blade_tube_gap(a, X[i:i + 20000]) >= 0.0)      # (a held blade: no cell margin)
            # (2027-01-01) the instrument housing too (chains.housing_gap): its gap to the setup with the port
            # allowance, >= the obstacles' distance + the cell's half diagonal times its lever (it pivots about the
            # port). Only the cells still free
            free = np.flatnonzero(ok)
            for i in range(0, len(free), 20000):
                j = free[i:i + 20000]
                hg, lv = self.chains.housing_margin(a, X[j])
                ok[j] = hg >= self.chains.setup_min + half * lv
            self.joint.masks[key] = ~ok.reshape(tuple(G.steps))
        return key[1], self.joint.masks[key]

    # ------------------------------------------------------------------ the uncut wax (layers.wax_solid)
    def _wax_setup(self, lay):
        """layers.wax_solid (wax_layers, 2026-12-22, user: SCOTS should find the way over and around the wax itself,
        not hand-set points above it): the wax NOT YET CUT is solid for the planner. A piece (layer i, strip k) is cut
        once the knife has reached the end of its slice; while the knife is on that slice (its contact leg, the only
        way through the wax: the task's own cut) the piece is cut behind the blade's edge. The wax under the removed
        layers stays solid. The knife's whole blade (its tip back along the blade, every 3 mm) and the nozzle's tip
        keep layers.solid_margin_knife / solid_margin_nozzle mm from it. A planner rule only, as the blade-in-sponge
        plane: the moves still come from the certified controllers; this removes the ones into the wax."""
        from .geometry import wax_layers, wax_strips, wax_strip_axis, wax_base
        from .instrument import Geometry
        cfg, w = self.cfg, self.cfg.task.wax
        knife = str(lay.get("knife", "right"))
        layers, strips, ax = wax_layers(cfg), wax_strips(cfg), wax_strip_axis(cfg)
        bl = cfg.rcm.arms[knife].blade
        z4, x4 = (np.asarray(bl[k], float) / np.linalg.norm(bl[k]) for k in ("z4", "x4"))
        a_hat, t_hat = np.zeros(3), np.zeros(3)
        a_hat[ax], t_hat[1 - ax] = np.sign(z4[ax]), np.sign(-np.cross(z4, x4)[1 - ax])
        e = float(Geometry.from_config(cfg, knife).e)
        slice_i = {wp.piece: n for n, wp in enumerate(self.R[knife].wps) if wp.contact and wp.piece is not None}
        pieces = [(i, k) for i in range(len(layers)) for k in range(len(strips))]
        if sorted(slice_i) != list(range(len(pieces))):
            raise ValueError("layers.wax_solid: every piece needs one slice (a contact point with its piece)")
        self.wax = {"C": np.asarray(w.center_xy, float), "R": float(w.radius), "ax": ax, "t": t_hat,
                    "layers": layers, "strips": [tuple(sorted(x)) for x in strips], "pieces": pieces,
                    "slice_i": slice_i, "knife": knife, "base": wax_base(cfg),
                    "blade": np.array([-s * a_hat for s in np.linspace(0.0, e, int(np.ceil(e / 3.0)) + 1)]),
                    "m": {a: float(lay.get("solid_margin_knife" if a == knife else "solid_margin_nozzle",
                                           2.0 if a == knife else 1.0)) for a in ARMS},
                    "inside_steps": {a: 0 for a in ARMS}, "tube": None}
        tb = self.cfg.task.get("tube")
        if getattr(self.c, "tube_keepout", False) and tb:
            # 2026-12-28 (user: "the tube is keep out for the knife"): the tube lying on the block (task.tube: its two
            # ends' xy, its axis height z, radius) is solid for the knife all along, a cylinder of radius + margin;
            # the gripper holds it (not solid for it)
            e0, e1 = (np.array([*map(float, xy), float(tb.z)]) for xy in tb.ends)
            self.blk["tube"] = (e0, e1, float(tb.radius) + float(getattr(self.c, "tube_margin", 0.0)))

    def wax_state(self):
        """(pieces cut, the piece being sliced or None): the knife's progress through its slices."""
        W, rk = self.wax, self.R[self.wax["knife"]]
        cut = sum(1 for j in W["slice_i"] if rk.done or rk.i > W["slice_i"][j])
        on = None if rk.done or not rk.wp.contact else rk.wp.piece
        return cut, on

    def wax_avoid(self, a):
        """(coop.free_cut, user 2026-12-25: "it should only take the first and last points of each strip as targets,
        and SCOTS plans the cut") the uncut wax as an avoid set of the knife's OWN reach table: (name of the wax
        state, the cells of its grid in the wax), or None. On a slice a cell is avoided only when all of it is in
        the wax (the cut plane is a face between two layers, thinner than a cell)."""
        W = self.wax
        if W is None or self.joint is None or a != W["knife"] or not getattr(self.c, "free_cut", False):
            return None
        cut, on = self.wax_state()
        name = f"c{cut}o{'' if on is None else on}"
        key = (a, name)
        if key not in self.joint.masks:
            G = self.joint.own[a]
            idx = np.stack(np.meshgrid(*[np.arange(n) for n in G.steps], indexing="ij"), axis=-1).reshape(-1, 3)
            pts = G.lb + idx * G.eta - self.off[a]
            hit = np.zeros(len(pts), bool)
            for i in range(0, len(pts), 50000):
                hit[i:i + 50000] = self.wax_hit(a, pts[i:i + 50000], shrink=0.0 if on is None else 0.5 * G.eta)
            self.joint.masks[key] = hit.reshape(tuple(G.steps))
        return name, self.joint.masks[key]

    def wax_hit(self, a, pts, shrink=0.0):
        """Which of arm a's tip positions pts would put its tool into the wax not yet cut (layers.wax_solid)."""
        W = self.wax
        pts = np.atleast_2d(np.asarray(pts, float))
        rk = self.R[W["knife"]]
        on = None if rk.done or not rk.wp.contact else rk.wp.piece
        free = a == W["knife"] and on is not None and bool(getattr(self.c, "free_cut", False))
        if a == W["knife"] and on is not None and not free:
            # the knife on its slice: the task's own straight cut. (Its blade's tip is ~3 mm past the strip: it runs
            # along the next strip's lower face, the same cut plane; 2026-12-22 the margin there stopped it at y 98)
            return np.zeros(len(pts), bool)
        X = (pts[:, None, :] + W["blade"][None]).reshape(-1, 3) if a == W["knife"] else pts
        # (free_cut, the knife on a slice: its piece is free, the other uncut wax solid by itself, no margin: the
        # cut plane is the face between its layer and the wax below / the next strip)
        m = (-float(getattr(self.c, "cut_margin", 0.5)) if free else W["m"][a]) - float(shrink)
        inside = np.hypot(X[:, 0] - W["C"][0], X[:, 1] - W["C"][1]) <= W["R"] + m
        hit = np.zeros(len(X), bool)
        for j, (i, k) in enumerate(W["pieces"]):
            if rk.done or rk.i > W["slice_i"][j]:
                continue                                            # cut
            if free and (on == j or W["layers"][i][1] > W["layers"][W["pieces"][on][0]][0] + 1e-6):
                continue        # the piece it is slicing; (user 2026-12-25) and all but the wax UNDER its layer
            (z0, z1), (lo, hi) = W["layers"][i], W["strips"][k]
            h = inside & (X[:, 2] >= z0 - m) & (X[:, 2] <= z1 + m) & (X[:, W["ax"]] >= lo - m) & (X[:, W["ax"]] <= hi + m)
            if on == j:                                             # being sliced: cut behind the blade's edge
                h &= X @ W["t"] >= float(self.p_now[W["knife"]] @ W["t"]) - m
            hit |= h
        if W["base"] is not None:
            hit |= inside & (X[:, 2] >= W["base"][0] - m) & (X[:, 2] <= W["base"][1] + m)
        return hit.reshape(len(pts), -1).any(axis=1) if a == W["knife"] else hit

    # ------------------------------------------------------------------ support (coop.support)
    def knife_samples(self, frm, to, step=3.0):
        n = max(1, int(np.ceil(float(np.linalg.norm(to - frm)) / step)))
        return [frm + (to - frm) * i / n for i in range(n + 1)]

    def reach_of(self, spot, samples, full=False, extra=0.0):
        """How far along the knife's samples (mm from the first) the gripper may stay at `spot`: tips and shafts over
        the planner's thresholds (pair only; full: also the pole, the camera and the plate through monitors.shafts)."""
        g, k = self.sup["arm"], OTHER[self.sup["arm"]]
        vg, vk = self.shaft_v[g], self.shaft_v[k]
        K = np.array(samples)
        tip = tools.gap_pairs(self.cfg, *((K, spot) if k == "right" else (spot, K))) - self.tip_th - self.c.tip_buffer
        sh = _seg_seg_many(K, K + vk, spot, spot + vg) - 2 * self.r_shaft - self.shaft_th - self.c.shaft_buffer
        ok = (tip >= extra) & (sh >= extra)
        if full:
            for i in range(len(K)):
                if not ok[i]:
                    break
                ok[i] = min(self.margins({k: K[i], g: spot}, {k: (K[i], K[i] + vk), g: (spot, spot + vg)})) >= extra
        bad = np.where(~ok)[0]
        last = len(K) - 1 if not len(bad) else int(bad[0]) - 1
        return -1.0 if last < 0 else float(np.linalg.norm(K[last] - K[0]))

    def best_spot(self, pk, kt, extra=0.0, low=False, inset=None, need_reach=None):
        """(spot, reach): the press spot on the sponge top (4 mm grid, 4 mm inside the edges, certified hold) that
        stays clear of the knife for the longest stretch of its way pk -> kt; ties: nearest the preferred spot. The
        point above it (hover) must be clear of the knife where it stands now. None if no spot is clear now."""
        st, g = self.sup, self.sup["arm"]
        base = 2.0 if (low or getattr(self.c, "support_inset", None) is not None) else 4.0
        want = max(float(getattr(self.c, "support_inset", 4.0)) - (2.0 if low else 0.0), base)
        if inset is None:
            # coop.support_inset (T11, user 2026-12-01: press 3 mm further onto the sponge): as far inside the edges
            # as still lets the cut advance; mm by mm back toward the edge only where nothing further in does
            # (never at the cost of the cut: a spot further in is taken only if the knife gets as far with it, within
            # coop.support_inset_cost mm, as with the best spot nearer the edge)
            st["via"] = {}                                       # (entry heights of the low spots, all insets)
            found = [(self.best_spot(pk, kt, extra, low, inset=float(ins)), float(ins)) for ins in np.arange(want, base - 0.1, -1.0)]
            found = [(sr, ins) for sr, ins in found if sr[0] is not None]
            if not found:
                return None, -1.0
            total = float(np.linalg.norm(kt - pk))
            far = max(min(sr[1], total) for sr, _ in found) - float(getattr(self.c, "support_inset_cost", 0.0))
            sr, ins = next((sr, ins) for sr, ins in found if min(sr[1], total) >= far - 1e-6)
            self.sup["inset"] = ins
            return sr
        key = ("low" if low else "std", inset)
        st["spots"] = st["spots"] or {}
        if key not in st["spots"]:
            lo, hi = self.sponge_lo, self.sponge_hi
            d = 1.0 if (low or getattr(self.c, "support_edge", None)) else 4.0    # (the room behind the knife is a narrow strip: every
                                                                  # mm; on a 2 mm grid from the front edge it was missed)
            # coop.support_edge (T11, user 2026-12-01): at least this far inside each edge [left, right, front, back]
            # (x low, x high, y low, y high), whatever the inset: the holds were in the air at the sponge's edges
            e = [float(v) for v in (getattr(self.c, "support_edge", None) or [0.0, 0.0, 0.0, 0.0])]
            st["spots"][key] = [np.array([x, y, st["z"]]) for x in np.arange(np.round(lo[0] + max(inset, e[0])), hi[0] - max(inset, e[1]) + 0.1, d)
                                for y in np.arange(np.round(lo[1] + max(inset, e[2])), hi[1] - max(inset, e[3]) + 0.1, d)
                                if self.holds(g, [x, y, st["z"]]) and (low or self.holds(g, [x, y, st["hover"]]))]
        samples = self.knife_samples(pk, kt, 1.0 if extra else 3.0)     # (to the mm where every mm of support counts)
        total = float(np.linalg.norm(kt - pk))
        ranked = []
        nav = float(getattr(self.c, "support_nav", 6.0))      # room to get there: over the route search's cell padding
        if low:
            # AROUND THE KNIFE (T11, user 2026-12-01): spots whose usual point 15 mm above is NOT clear (under the
            # knife's shaft, behind the blade) may be entered LOWER: the highest of a few heights over the sponge top
            # that is certified and clear of the knife as it stands. How the gripper gets there, around the waiting
            # knife, is the pair search's business.
            top = float(self.sponge_hi[2])
            heights = [st["hover"]] + [top + d for d in (10.0, 6.0, 3.0)]
        for sp_ in st["spots"][key]:
            r = self.reach_of(sp_, samples, extra=extra)
            if r < 0.0 or self.reach_of(sp_, samples[:1], extra=nav) < 0.0:
                continue
            if low:
                # (straight above it, or above and 6 mm to a side: e.g. from behind, over the sponge's back edge)
                hz = next(((sp_[0] + dx, sp_[1] + dy, h) for h in heights
                           for dx, dy in ((0, 0), (0, 6), (6, 0), (6, 6), (-6, 6), (-6, 0), (0, -6))
                           if self.holds(g, [sp_[0] + dx, sp_[1] + dy, h])
                           and self.reach_of(np.array([sp_[0] + dx, sp_[1] + dy, h]), samples[:1], extra=nav) >= 0.0), None)
                if hz is None:
                    continue
                st["via"][tuple(sp_)] = hz
            if low or self.reach_of(np.array([sp_[0], sp_[1], st["hover"]]), samples[:1], extra=nav) >= 0.0:
                ranked.append((-round(min(r, total) / (1.0 if extra else 6.0)), float(np.linalg.norm(sp_[:2] - st["prefer"][:2])), tuple(sp_)))
        for _, _, sp_ in sorted(ranked)[:12]:                       # the full check on the best few
            sp_ = np.array(sp_)
            r = self.reach_of(sp_, samples, full=True, extra=extra)
            if r >= 0.0:
                return sp_, r
        return None, -1.0

    def around(self, frm, to, K, nav, park=None):
        """Target points for the gripper from `frm` to `to` AROUND the knife standing at K (T11, user 2026-12-01: "the
        gripper should go around the knife and hold from somewhere else"): cheapest path on a 4 mm grid of points where
        the gripper may stand still (certified) with the pair's clearances >= nav over the planner's thresholds (cells
        with less than the conflict trigger + 1 cost 3x), pulled straight where the straight piece is as clear. None
        if there is no such way. The motion along it is still chosen step by step by the pair search.
        park (a list of knife points) instead of `to`: the way ends at the nearest point that is clear, by the conflict
        trigger + 3, of the knife at EVERY one of those points (a place to wait while the knife draws back)."""
        import heapq
        st, g = self.sup, self.sup["arm"]
        k = OTHER[g]
        vg, vk = self.shaft_v[g], self.shaft_v[k]
        if st.get("grid") is None:
            lo, hi = self.sponge_lo, self.sponge_hi
            xs, ys = np.arange(lo[0] - 60, hi[0] + 60.1, 4.0), np.arange(lo[1] - 60, hi[1] + 60.1, 4.0)
            zs = np.arange(hi[2] + 3.0, hi[2] + 52.0, 4.0)
            G = np.array([[x, y, z] for x in xs for y in ys for z in zs])
            st["grid"] = (xs, ys, zs, G, np.array([self.holds(g, x) for x in G]))
        xs, ys, zs, G, cert = st["grid"]
        shape = (len(xs), len(ys), len(zs))

        def pair(X):                                                # the pair's margins at gripper points X
            X = np.atleast_2d(X)
            tip = tools.gap_pairs(self.cfg, *((K, X) if k == "right" else (X, K))) - self.tip_th - self.c.tip_buffer
            sh = _seg_seg_many(X, X + vg, K, K + vk) - 2 * self.r_shaft - self.shaft_th - self.c.shaft_buffer
            return np.minimum(tip, sh)
        m = np.where(cert, pair(G), -np.inf).reshape(shape)
        wide = float(self.c.trigger) + 1.0
        cell = lambda x: tuple(int(np.argmin(np.abs(a - v))) for a, v in zip((xs, ys, zs), x))
        a, b = cell(frm), (cell(to) if park is None else None)
        m[a] = max(m[a], float(pair(np.asarray(frm, float))[0]))  # (where it really stands, not its grid cell's centre)
        if b is not None:
            m[b] = max(m[b], float(pair(np.asarray(to, float))[0]))
        # (where it stands it may have less than nav, e.g. just after letting go of a spot behind the knife: the way
        # then has to gain room from the first step on; it must not be in conflict, and the far end needs nav)
        if m[a] < 0.0 or (b is not None and m[b] < nav):
            return None
        if park is not None:
            K0, free = K, np.full(len(G), np.inf)
            for K in park:
                free = np.minimum(free, pair(G))
            K = K0
            free = (np.where(cert, free, -np.inf) >= wide + 2.0).reshape(shape)
        dist, prev, heap = {a: 0.0}, {}, [(0.0, a)]
        while heap:
            d, c = heapq.heappop(heap)
            if c == b or (park is not None and free[c]):
                b = c
                break
            if d > dist[c]:
                continue
            for e in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)):
                n = (c[0] + e[0], c[1] + e[1], c[2] + e[2])
                if not all(0 <= n[i] < shape[i] for i in range(3)) or m[n] < nav:
                    continue
                dn = d + (1.0 if m[n] >= wide else 3.0)
                if dn < dist.get(n, np.inf):
                    dist[n], prev[n] = dn, c
                    heapq.heappush(heap, (dn, n))
        if b is None or b not in dist:
            return None
        cells = [b]
        while cells[-1] != a:
            cells.append(prev[cells[-1]])
        pts = [np.asarray(frm, float)] + [np.array([xs[c[0]], ys[c[1]], zs[c[2]]]) for c in cells[::-1]] + ([np.asarray(to, float)] if park is None else [])

        def clear(u, v):                                            # the straight piece u -> v, every 2 mm
            n = max(1, int(np.ceil(float(np.linalg.norm(v - u)) / 2.0)))
            X = np.array([u + (v - u) * i / n for i in range(n + 1)])
            need = min(wide, float(pair(u)[0]), float(pair(v)[0]))  # (never tighter than its own ends, nav at least;
            need = max(nav, need) if need >= nav else need          # from an end with less than nav: at least that end's)
            return bool(np.all(pair(X) >= need - 1e-6)) and all(self.holds(g, x) for x in X) \
                and all(min(self.margins({k: K, g: x}, {k: (K, K + vk), g: (x, x + vg)})) >= 0.0 for x in X[::2])
        out, i = [], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not clear(pts[i], pts[j]):
                j -= 1
            if j == i + 1 and not clear(pts[i], pts[j]):
                return None
            out.append(pts[j])
            i = j
        return out

    def support_step(self, p, now, events):
        """Once per step: keep, give up or re-take the gripper's support (see __init__). It only rewrites the two
        routes' next target points; every motion is still chosen by the pair search from certified inputs."""
        st = self.sup
        g, k = st["arm"], OTHER[st["arm"]]
        rg, rk = self.R[g], self.R[k]
        if rg.done or rk.done:
            return
        if st["mode"] == "ended":
            return
        if st["mode"] == "moving":                              # the knife waits until the gripper presses again
            if st["wait"] in rg.reached:
                st["mode"] = "hold"
            return
        if rk.wp.sync in st["tags"] and rk.wp.sync != st["tag"]:    # the next stroke (the cut back) begins
            st["tag"] = rk.wp.sync
        if rk.wp.sync != st["tag"] or not rk.wp.contact:        # (only while the knife is on its cut)
            return
        later = st["tags"][st["tags"].index(st["tag"]) + 1:]     # strokes still to come: the gripper holds for them too
        kt, c = rk.wp.p, self.c
        remaining = float(np.linalg.norm(kt - p[k]))
        need = min(float(getattr(c, "support_stretch", 15.0)), remaining)
        if st["mode"] == "hold":
            # (pressing = standing at its next support target point, also while an earlier target point at the same spot is
            # still open: 2026-12-01, the check started ~1 s late and the knife came 4 mm closer than meant)
            js = next((i for i in range(rg.i, len(rg.wps)) if rg.wps[i].support), None)
            if js is None or not (self.at_wp(g, p) if js == rg.i else self.near(p[g], rg.wps[js].p)) \
                    or remaining < 1.0:
                return
            nrep = js - rg.i + 2 + int(st["out"]) + len(later)   # up to the hold (all its holds) and the lift after it
            look = min(float(getattr(c, "support_look", 4.0)), remaining)
            room = float(getattr(c, "support_margin", 5.0))     # it lets go while it still has room to move away
            # (the PAIR's clearances only: the knife's own distance to the plate at the back edge is not the gripper's
            # to solve, and counted here it made the gripper let go before the cut began)
            ahead = self.knife_samples(p[k], kt, 1.0)
            # A spot entered low, behind the knife: the point it lifts to must stay clear too, or it could not leave.
            # It may lift straight up or up and 6 mm away to a side (e.g. back over the sponge's edge, away from the
            # returning knife); it holds on while one of these stays clear a whole knife step ahead, and leaves by
            # the one that stays clear longest.
            lift_p = np.array([p[g][0], p[g][1], st.get("cur_via", st["hover"])])
            up_ok = True
            clear_mm = self.reach_of(p[g], ahead, extra=room)       # how far the knife may still go with this hold
            if lift_p[2] != st["hover"]:
                navl = float(getattr(c, "support_nav", 6.0))
                cands = [lift_p] + [lift_p + np.array([dx, dy, 0.0]) for dx, dy in ((0, 6), (6, 0), (0, -6), (-6, 0), (6, 6), (-6, 6), (6, -6), (-6, -6))]
                cands = [x for x in cands if self.holds(g, x)]
                far = [(self.reach_of(x, ahead, extra=navl), -float(np.linalg.norm(x - lift_p)), i) for i, x in enumerate(cands)]
                best = max(far)
                clear_mm = min(clear_mm, best[0])
                up_ok = best[0] >= min(max(look, min(rk.wp.step, 1.0 if clear_mm < 2 * self.step_mm else rk.wp.step)), remaining)
                now_ok = [(f, d, i) for f, d, i in far if f >= 0.0]          # (to leave by: clear where the knife stands)
                lift_p = cands[max(now_ok)[2]] if now_ok else lift_p
            # (the last two steps' worth before a hand-over the knife creeps at 1 mm a step, 10 mm/s: at 3 mm a step it
            # stopped up to 2 mm early, and the next hold was not yet clear there)
            rk.wp.step = 1.0 if clear_mm < 2 * self.step_mm else self.step_mm
            if self.reach_of(p[g], ahead, extra=room) >= look and up_ok:
                return                                           # the next few mm of the cut are clear
            rk.wp.step = self.step_mm
            events.append({"t": now, "event": "elect", "leader": k,
                           "rule": "support: the cut comes too close to the pressing gripper, the gripper lets go",
                           "margin_mm": round(min(self.margins(p, self.s_now)), 1)})
            # (it lifts to the height it came in at: over a spot behind the knife the usual height is not clear)
            lift = TargetPoint(lift_p, self.step_mm)
            if getattr(c, "support_wait", False):
                # T11 (user 2026-12-01): the knife never cuts unsupported. It stops the moment the gripper lets go
                # and goes on only once the gripper presses again, wherever that lets the cut advance (any stretch
                # beyond the let-go rule's own look-ahead, however short; spots ranked to the mm). No such spot: the cut ends.
                needw = min(look + float(getattr(c, "support_gain", 3.0)), remaining)
                # (it keeps pressing for support_settle steps first: on the arms the knife coasts ~1 mm to its stop)
                stay = TargetPoint(p[g], self.step_mm, dwell=int(getattr(c, "support_settle", 4)), contact=True)
                spot, reach = self.best_spot(p[k], kt, extra=room, need_reach=needw)
                if spot is None or reach < needw:                # nowhere the usual way: around the knife
                    spot, reach = self.best_spot(p[k], kt, extra=room, low=True, need_reach=needw)
                if spot is not None and reach >= needw and st["via"].get(tuple(spot)) is None:
                    st["via"][tuple(spot)] = (spot[0], spot[1], st["hover"])   # (the usual point above it: the way there is searched
                                                                 # too, straight at it the pair search wandered for minutes)
                if spot is not None and reach >= needw and st["via"].get(tuple(spot)) is not None:
                    # around the knife: the way in with the knife where it stands, the way out with the knife at the
                    # end of its cut (it waits there until the gripper has left: it draws back past that spot)
                    nav = float(getattr(c, "support_nav", 6.0))
                    entry = np.array(st["via"][tuple(spot)], float)
                    # (the knife stands at the end of its cut, or lifted out of it when it leaves straight up, st.out)
                    k_end = rk.wps[rk.i + 1].p if st["out"] else kt
                    back = [w.p for w in rk.wps[rk.i + 1 + int(st["out"]):]]     # the knife's way after that
                    back = [x for u, v in zip([k_end] + back[:-1], back) for x in self.knife_samples(u, v, 5.0)]
                    way_in = self.around(lift.p, entry, p[k], nav)
                    # (strokes still to come: it stays for them, no way out yet; the next regrip finds its own)
                    way_out = None if (way_in is None or later) else self.around(entry, None, k_end, nav, park=back)
                    if way_in is None or (way_out is None and not later):
                        spot = spot if st["via"][tuple(spot)][2] == st["hover"] else None     # (the usual way then)
                    else:
                        self._regrip(p, spot, reach, [stay, lift], nrep, now, events, way=(way_in, way_out))
                        return
                if spot is not None and reach >= needw:
                    self._regrip(p, spot, reach, [stay, lift], nrep, now, events)
                elif st["out"] or later:
                    # the cut ends here, and the gripper KEEPS PRESSING where it is: the knife's cut target becomes
                    # where it stands; it then cuts back from there (strokes to come), or leaves the sponge from
                    # there along its blade (away from the gripper). The gripper's own target points stay as they are
                    events.pop()                                 # (it does not let go after all)
                    rk.wp.p = p[k].copy()
                    if not later:
                        nx = rk.wps[rk.i + 1]
                        nx.p = self.exit_point(p[k])
                        rk.wps[rk.i + 2].p[:2] = nx.p[:2]
                        st.update(mode="ended")
                    events.append({"t": now, "event": "cut_ends", "arm": k, "uncut_mm": round(remaining, 1),
                                   "how": "no press spot lets the cut advance: the knife does not cut unsupported, the cut ends here"})
                    return
                else:                                            # the cut ends here: the knife's cut target
                    park, _ = self.clearance_target(g, {g: lift.p, k: p[k]}, k, p[k])   # becomes where it stands; it
                    rg.wps[rg.i:rg.i + nrep] = [lift, TargetPoint(park, self.step_mm, sync=st["tag"])]    # waits there
                    rg.seg_from, rg.dwelt = p[g].copy(), 0       # (same sync tag) until the gripper is clear, then
                    rk.wp.p = p[k].copy()                        # both go on with their routes (the knife draws back)
                    if self.exit_dir is not None and "back" in st["tags"]:
                        # (the cut back ends inside the sponge: the knife leaves it from here along its blade, then
                        # up, instead of heading for its next target point through the sponge)
                        out = TargetPoint(self.exit_point(p[k]), self.step_mm, contact=True)
                        out.blade = True
                        up = TargetPoint([out.p[0], out.p[1], st["hover"] + 15.0], self.step_mm)
                        rk.wps[rk.i + 1:rk.i + 1] = [out, up]
                    st.update(mode="ended")
                if st["mode"] == "ended":
                    events.append({"t": now, "event": "cut_ends", "arm": k, "uncut_mm": round(remaining, 1),
                                   "how": "no press spot lets the cut advance: the knife does not cut unsupported, the cut ends here"})
                return
            spot, reach = self.best_spot(p[k], kt)
            if spot is not None and reach >= need:
                self._regrip(p, spot, reach, [lift], nrep, now, events)
            else:                                                # no spot is clear long enough: stay clear, look again
                park, _ = self.clearance_target(g, {g: lift.p, k: p[k]}, k, kt)
                wait = TargetPoint(park, self.step_mm, sync=st["tag"])
                rg.wps[rg.i:rg.i + nrep] = [lift, wait]
                rg.seg_from, rg.dwelt = p[g].copy(), 0
                st.update(mode="away", last=p[k].copy())
                events.append({"t": now, "event": "make_way", "arm": g, "target": park.tolist(),
                               "how": "lets go of the sponge: no spot stays clear of the knife long enough"})
        elif st["mode"] == "away":
            if np.linalg.norm(p[k] - st["last"]) < float(getattr(c, "support_every", 5.0)) \
                    or remaining < float(getattr(c, "support_min", 8.0)):
                return
            st["last"] = p[k].copy()
            spot, reach = self.best_spot(p[k], kt)
            if spot is not None and reach >= need:
                j = next(i for i in range(rg.i, len(rg.wps)) if rg.wps[i].sync == st["tag"])    # the waiting point
                self._regrip(p, spot, reach, [], j - rg.i + 1, now, events)      # (straight on from where it is)

    def _regrip(self, p, spot, reach, before, replace, now, events, way=None):
        """The gripper goes to press at `spot`; the knife waits where it is until it does."""
        st = self.sup
        g, k = st["arm"], OTHER[st["arm"]]
        rg, rk = self.R[g], self.R[k]
        st["n"] += 1
        tag = f"support{st['n']}"
        above = [spot[0], spot[1], st["hover"]]
        hold = TargetPoint(spot, self.step_mm, contact=True, sync=st["tag"])
        hold.support = True
        later = [TargetPoint(spot, self.step_mm, contact=True, sync=t) for t in st["tags"][st["tags"].index(st["tag"]) + 1:]]
        for w in later:                                          # (it supports the strokes still to come from here too)
            w.support = True
        st["cur_via"] = float(st["via"][tuple(spot)][2]) if (way is not None and tuple(spot) in st["via"]) else st["hover"]
        if way is None:
            go, leave = [TargetPoint(above, self.step_mm)], [TargetPoint(above, self.step_mm)]
        else:
            go = [TargetPoint(x, self.step_mm) for x in way[0]]
            if way[1] is None:                                  # (it stays for the next stroke)
                leave = [TargetPoint([spot[0], spot[1], st["cur_via"]], self.step_mm)]
            else:
                leave = [TargetPoint(x, self.step_mm) for x in way[1]]
                leave[-1].sync = "cleared"                      # parked clear of the knife's whole way back: it waits
                leave.append(TargetPoint(way[1][-1], self.step_mm, sync="knife_out"))  # there until the knife is out
        holds = [hold] + later + ([TargetPoint(spot, self.step_mm, contact=True, sync="out")] if st["out"] else [])
        press = TargetPoint(spot, self.press_step, contact=True, sync=tag)
        if self.press_step < self.step_mm and go[-1].p[2] > spot[2] + self.press_from + 0.5:
            # the slow last stretch starts press_from above the spot ON THE LINE from where it comes in (straight
            # above, or above and to a side for a spot behind the knife: straight above is not clear there)
            e = go[-1].p
            go.append(TargetPoint(spot + (e - spot) * self.press_from / (e[2] - spot[2]), self.step_mm))
        if np.linalg.norm(go[-1].p[:2] - spot[:2]) > 0.5:
            press.straight = True                                # (it comes down along that line, not around it)
        rg.wps[rg.i:rg.i + replace] = before + go + [press] + holds + leave
        rg.seg_from, rg.dwelt = p[g].copy(), 0
        wait = TargetPoint(p[k], self.step_mm, contact=True, sync=tag)
        wait.blade = True
        rk.wps.insert(rk.i, wait)
        if way is not None and way[1] is not None:               # the knife stays at the end of its cut until then
            j = rk.i + 1 + int(st["out"])                        # the cut's end, or the lift out of it
            end = TargetPoint(rk.wps[j].p, self.step_mm, contact=True, sync="cleared")
            end.blade = True
            rk.wps.insert(j + 1, end)
            rk.wps[-1].sync = "knife_out"
        st.update(mode="moving", wait=tag)
        events.append({"t": now, "event": "regrip", "arm": g, "target": [float(v) for v in spot],
                       "how": f"presses again where it stays clear for the next {reach:.0f} mm of the cut; the knife waits"
                              + ("" if way is None else f" (its way there is searched around the knife: {len(way[0])} target points)"
                                 + ("" if way[1] is None else "; the knife then waits at the end of its cut until the gripper has left"))})

    def exit_point(self, end):
        """Where the knife's tip is out of the sponge after sliding back along its blade from the cut's end."""
        e = self.exit_dir
        return np.round(np.asarray(end, float) + e * (float(self.sponge_hi[2]) + 3.0 - float(end[2])) / e[2])

    def in_sponge(self, x):
        x = np.atleast_2d(x)
        return np.all((x >= self.sponge_lo - 1e-6) & (x <= self.sponge_hi + 1e-6), axis=1)

    # ------------------------------------------------------------------ geometry
    def free_cells(self, a, p, s):
        """Cells of arm a's field clear of the other arm as it stands now (tip-tip and shaft-shaft, with the coop
        buffers and half a sampled cell's diagonal)."""
        F, o = self.fields[a], OTHER[a]
        pad = F.h * np.sqrt(3) / 2
        need = self.tip_th + self.c.tip_buffer + pad
        if self.rel is not None and self.stop_clear:
            # 2026-12-22 (tube_cut without the gripper's side corners): each pair of moves keeps the planner's own
            # stopping budget (stop_margin: tools' gap >= threshold + delay spread + braking), so the field
            # keeps the same clearance (at u_max, the arm's own top speed). With the 20 mm + pad here the field's way
            # past the knife standing in cut B ran 22.8 mm from it, every step of it was refused and the two stalled.
            # (+ the pad: on the edge itself the pair check, on the tips predicted tau ahead at the real closing
            # speed, refused the steps; the arm's own cells and a blocked target are free / taken care of below)
            need = max(self.tip_th + self.c.tip_buffer, self.tool_need(self.v_run)) + pad
        tip_ok = tools.gap_pairs(self.cfg, *((F.x, p[o]) if a == "right" else (p[o], F.x))) >= need
        v = self.shaft_v[a]
        sh = _seg_seg_many(F.x, F.x + v, *s[o]) - 2 * self.r_shaft
        sh_need = self.shaft_th + max(float(self.c.shaft_buffer), self.drift_tool) + pad      # (+ the tools' drift)
        free = tip_ok & (sh >= sh_need)
        if self.wax is not None:                                # (layers.wax_solid) not through the uncut wax
            free &= ~self.wax_hit(a, F.x)
        # the cells around the arm itself are free, so that its way always starts where it stands (it may be closer
        # than the clearance above, e.g. at a hold next to the other arm; the pair check decides each step)
        free |= np.linalg.norm(F.x - p[a], axis=1) <= 1.5 * F.h
        if getattr(self.c, "planar", False):                    # one height: the layer of cells at the tip's z
            free &= np.abs(F.x[:, 2] - p[a][2]) <= F.h / 2 + 1e-6
        return free

    def field_value(self, a, p, s, target, pts):
        """Cost-to-go of points pts for arm a toward target around the other arm (re-solved when the target
        changed or the other arm moved more than coop.field_refresh mm)."""
        key = self.field_key[a]
        o = OTHER[a]
        ws = self.wax_state() if self.wax is not None else None
        if key is None or not np.allclose(key[0], target) or np.linalg.norm(key[1] - p[o]) > self.c.field_refresh \
                or key[2] != ws:
            self.fields[a].solve(target, self.free_cells(a, p, s))
            self.field_key[a] = (np.asarray(target, float).copy(), p[o].copy(), ws)
        return self.fields[a].value(pts)

    # ------------------------------------------------------------------ geometry (pairs)
    def shaft(self, a, q):
        tip, end = self.arm[a].shaft(q)
        return tip - self.off[a], end - self.off[a]

    def stop_need(self, speed):
        """The planner's own stopping budget (mm) at a closing speed (mm/s): where the arms may be a delay later
        (2 w_max tau) + the distance to brake from that speed (v^2 / 2 b_decel), from the robot model."""
        return clr.delay_spread(self.cfg) + clr.braking(speed, self.cfg)

    def tool_need(self, speed):
        """The gap (mm) the planner keeps between the tools at a closing speed: the tool limit + both tools' drift
        (drift_tools) + the stopping budget."""
        return self.tip_th + self.drift_tool + self.stop_need(speed)

    def stop_margin(self, pr, pl, ur, ul):
        """tools.gap - (the tool limit + the stopping budget) for tips at pr, pl moving at ur, ul (mm/s): the tips
        taken timing.tau ahead (the command delay), the budget at their closing speed."""
        tau = float(self.cfg.timing.tau)
        a, b = np.asarray(pr, float) + tau * np.asarray(ur, float), np.asarray(pl, float) + tau * np.asarray(ul, float)
        return tools.gap(self.cfg, a, b) - self.tool_need(clr.closing_speed(a, b, ur, ul))

    def margins(self, p, s, u=None):
        """(tip-tip, shafts) margins over the plan check's thresholds + the coop buffers (mm); the shaft margin
        covers the shafts and the housings to each other, the pole, the camera, the plate and the obstacles
        (clearance.shaft_cases; an obstacle needs obstacle_min_distance). u = {arm: planned velocity}: each shaft
        case also keeps the planner's stopping budget at its closing speed (coop.stop_clear), else at rest."""
        tip = tools.gap(self.cfg, p["right"], p["left"]) - self.tip_th - self.c.tip_buffer
        ur, ul = (None, None) if u is None else (u["right"], u["left"])
        sh = min((d if clr.tool_pair(n) else d - self.obst_more) - self.shaft_th
                 - max(float(self.c.shaft_buffer), (self.drift_tool if clr.tool_pair(n) else self.drift_obst)
                       + self.stop_need(c) if self.stop_clear else 0.0)       # (+ the drift: obstacles A, tools B)
                 for n, d, c in clr.shaft_cases(self.cfg, s["right"], s["left"], ur, ul))
        return tip, sh

    def candidates(self, a, p, q, target, wp, hold_only=False, cap=None, no_reach=False):
        """[(u, p_next, q_next, shaft_next)] of arm a, best first (hold appended when certified)."""
        safe = self.ctrl[a].safe_inputs(p + self.off[a])
        if not len(safe):
            raise RuntimeError(f"coop: {NAMES[a]} tip {p.tolist()} is outside its certified domain")
        from_reach = False
        if self.reach_on and not hold_only and not no_reach:
            # REACH (user 2026-11-30, as on the Frankas): the moves come from this arm's reach controller, synthesized by
            # pFaces from a specification that holds its TARGET and its keep-outs; and each must also be in its robust
            # safety controller. Only where the reach controller offers nothing (inside the target cell: the last
            # 1-2 mm to the exact point; or outside its winning set) the safety controller's moves are used.
            from . import synthesis
            # (ONE specification file for both arms, as on the Frankas: it holds this arm's target and the other
            # arm's current target, each under its robot id; each arm reads its own slice of the one result)
            o = OTHER[a]
            self.reach_target = getattr(self, "reach_target", {})
            self.reach_target[a] = np.asarray(target, float)
            peer = self.reach_target.get(o)
            if peer is None:
                peer = self.R[o].wp.p if not self.R[o].done else self.p_now[o]
            bits, _ = synthesis.reach_controller(self.cfg, a, np.asarray(target, float) + self.off[a],
                                                 speed_3d=float(self.c.speed_3d_max),
                                                 peer_target_base=np.asarray(peer, float) + self.off[o])
            r = None if bits is None else synthesis.reach_inputs(bits, self.ctrl[a], p + self.off[a])
            c_ = self.ctrl[a].cell(p + self.off[a])
            both = None if r is None else (r & self.ctrl[a].allowed[c_])
            if both is not None and wp is not None and cap is None:     # (a slow target point: only moves within its
                both = both & np.all(np.abs(self.ctrl[a].inputs) <= wp.step / self.dt + 1e-9, axis=1)   # speed cap count)
            if both is not None and both.any():
                safe = self.ctrl[a].inputs[both]
                self.reach_stats[0] += 1
                from_reach = True
            else:
                self.reach_stats[1] += 1
        u_cap = float(cap if cap is not None else (wp.step / self.dt if wp is not None else self.c.u_max))
        v3 = float(self.c.speed_3d_max)
        if getattr(self, "_wide", False):
            # (2026-12-24, plan at 7.5 / 8 mm/s under the 10 mm/s cap) when no pair at the plan's speed is certified:
            # up to the hardware cap. Next to the edge of the relative winning set one arm standing needs the other
            # at 10 on one axis (7.5 moves 0.75 mm a step, under the 0.8 mm the two drifts can close): tube_cut, the
            # knife in its cut, the gripper's escape. Rare steps; the playback catches up after them
            u_cap = v3 = float(self.cfg.safety.hardware_speed_cap)
        safe = safe[np.all(np.abs(safe) <= u_cap + 1e-9, axis=1)
                    & (np.linalg.norm(safe, axis=1) <= v3 + 1e-9)]
        if from_reach and not len(safe):
            # 2026-12-22 (wax_layers, knife_back planner): the reach controller's moves all head straight for the
            # target; to a target diagonally ahead and below at full speed they were all faster than speed_3d_max
            # (e.g. (0, -30, -30): 42 mm/s), the knife had NO move, not even standing, 8 mm from its slice start.
            # Then the safety controller's (as when the reach controller offers nothing)
            return self.candidates(a, p, q, target, wp, hold_only=hold_only, cap=cap, no_reach=True)
        du = float(getattr(self.c, "du_max", 0) or 0)            # acceleration limit (per axis per step)
        keep = int(getattr(self.c, "u_dwell", 1) or 1)          # no speeding up / reversing for this many steps
        # (2026-12-22, wax_layers knife_back planner) the smoothness limits below give way when nothing smooth is
        # left; so too when everything smooth goes into the uncut wax: the knife heading down to its waiting spot past
        # the wax had only moves on down into it (84 of its 147 moves were clear) and NO move at all
        if self.wax is not None and not hold_only and len(safe) and not self.wax_hit(a, p)[0]:
            clear = ~self.wax_hit(a, p + self.dt * safe)
        else:
            clear = np.ones(len(safe), bool)
        if self.u_age[a] < keep:
            up = self.u_prev[a]                                 # (slowing down, per axis toward 0, always allowed)
            same = np.all((safe * up >= -1e-9) & (np.abs(safe) <= np.abs(up) + 1e-9), axis=1)
            if (same & clear).any() and not hold_only:
                safe, clear = safe[same], clear[same]
        if hold_only and np.all(np.abs(safe) < 1e-9, axis=1).any():
            du = 0.0        # an arm that has to wait where it stands STOPS (2026-12-01: with the acceleration limit a
                            # knife told to wait at full speed had no certified-smooth stop and rocked +-1.5 mm about
                            # its waiting point, in the sponge); the follower smooths the stop
        if du > 0:
            smooth = np.all(np.abs(safe - self.u_prev[a]) <= du + 1e-9, axis=1)
            if (smooth & clear).any() or (smooth.any() and not clear.any()):
                safe = safe[smooth]
        zero = np.all(np.abs(safe) < 1e-9, axis=1)
        if hold_only and zero.any():
            safe = safe[zero]
        elif getattr(self.c, "planar", False):                    # the whole task at one height (both arms)
            safe = safe[np.abs(safe[:, 2]) < 1e-9]
        if not len(safe):
            return []
        nxt = p + self.dt * safe
        # (2026-12-22) ranked by where the arm would STOP from there (its next position + its braking way at the
        # acceleration limit du_max), not by the next position: greedy on the next position the knife, 1 mm from its
        # slice start at 20 mm/s, overshot, swung back and circled it +-2 mm (wax_layers, knife_back planner)
        cost = np.linalg.norm(nxt + self.stop_ahead(safe) - target, axis=1) + 1e-3 * np.linalg.norm(safe, axis=1)
        self.rank_cost = getattr(self, "rank_cost", {})
        self.rank_cost[a] = None
        if self.fields is not None and not hold_only and not (wp is not None and wp.straight) \
                and np.linalg.norm(target - p) > 3.0:              # around the other arm (cost-to-go field)
            v = self.field_value(a, self.p_now, self.s_now, target, nxt)
            F_ = self.fields[a]
            if float(F_.value(p[None])[0]) <= 1.5 * F_.h or (
                    np.linalg.norm(target - p) <= 2.0 * F_.h and float(F_.value(np.asarray(target, float)[None])[0]) > 1.5 * F_.h):
                # (2026-12-22, wax_layers knife_back planner) or near a target the field has as blocked (the nozzle
                # waiting 30.9 mm from the knife's slice start, legal for the pair check, under the field's 27.7 mm +
                # half a cell): the field sent the knife 1 mm from its start up and back to its nearest free cell, and
                # the two swapped the right of way for 700 s. Within two cells of it: straight, the pair check decides
                # (2026-12-22) at the field's end already: a target closer to the other arm than the field's
                # clearance (tube_cut: the tube's start, 29.9 mm from the knife standing in cut B) has its field from
                # the nearest free cell, where the arm then stood 3.6 mm short. The last mm: straight, the pair check
                v = np.full(len(nxt), np.nan)
            elif from_reach:
                # 2026-12-22 (tube_cut, no side corners): the reach controller's moves all head for the target (its
                # specification has the target, not where the other arm stands), so they cannot go around the other
                # arm (at cut B none that went downhill on the field was certified by the relative controller). While
                # the field routes this arm, its moves come from its SAFETY controller (also certified), which has the
                # moves around; elsewhere (straight legs, the last 3 mm, no field) the reach controller's
                self.reach_stats[2] = self.reach_stats[2] + 1 if len(self.reach_stats) > 2 else 1
                return self.candidates(a, p, q, target, wp, hold_only=hold_only, cap=cap, no_reach=True)
            if np.isfinite(v).any():
                cost = np.where(np.isfinite(v), v, np.inf) + 1e-3 * np.linalg.norm(safe, axis=1)
                # (2026-12-22) the pair ranking (plan) uses this cost-to-go too, not the straight distance: else a
                # step around the other arm ranked below standing still and both stood (tube_cut, cut B, no corners)
                self.rank_cost[a] = {tuple(np.round(x, 6)): float(c_) for x, c_ in zip(nxt, v) if np.isfinite(c_)}
        line_ok = np.ones(len(safe), bool)
        if wp is not None and wp.straight and not hold_only and np.allclose(target, wp.p):
            line_end = self.R[a].wp.p if not self.R[a].done else wp.p          # the route's own line (also when sliding)
            if _seg_point(self.R[a].seg_from, line_end, p) <= 1.01:            # on its line: stay on it
                off = np.array([_seg_point(self.R[a].seg_from, line_end, x) for x in nxt])
                cost, line_ok = cost + 3.0 * off, off <= 1.01
        n = self.blade_n[a]
        if n is not None and not hold_only:          # a blade in the sponge moves only within its own plane
            touch = self.in_sponge(p)[0] | self.in_sponge(nxt)
            ref = self.anchor[a] if self.anchor[a] is not None else p
            line_ok &= ~touch | (np.abs((nxt - ref) @ n) <= self.blade_tol + 1e-9)
        if self.wax is not None and not hold_only and not self.wax_hit(a, p)[0]:
            line_ok &= ~self.wax_hit(a, nxt)                    # (layers.wax_solid) not into the uncut wax
        order = [int(j) for j in np.argsort(cost, kind="stable") if line_ok[j] and np.isfinite(cost[j])]
        # with SCOTS choosing the pair (coop.pairs: scots) each arm offers more moves (coop.rel_candidates): the best few
        # toward the target can all be refused by the relative controller while a slower or sideways one is certified
        n_c = int(getattr(self.c, "rel_candidates", 40) or 40) if getattr(self, "rel", None) is not None \
            else int(self.c.candidates)
        picked = order if getattr(self, "_wide", False) else order[:n_c]     # (_wide: see the pair search)
        z = np.where(np.all(np.abs(safe) < 1e-9, axis=1))[0]
        if len(z) and int(z[0]) not in picked:
            picked.append(int(z[0]))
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
        if from_reach and not any(np.any(np.abs(x[0]) > 1e-9) for x in out):
            # (2026-12-22) the reach controller's moves (all toward the target) were all filtered out here (the speed
            # caps, the uncut wax): the safety controller's moves, as where the reach controller offers nothing
            return self.candidates(a, p, q, target, wp, hold_only=hold_only, cap=cap, no_reach=True)
        return out

    def stop_ahead(self, u):
        """The way (mm, per axis, signed) an arm moving at u covers while it slows to rest at the acceleration limit
        coop.du_max per step: from 10 mm/s none (one step stops it), from 20 mm/s dt * 10, from 30 dt * (20 + 10)."""
        u = np.asarray(u, float)
        du = float(getattr(self.c, "du_max", 0) or 0)
        if du <= 0:
            return np.zeros_like(u)
        v = np.abs(u)
        k = np.floor((v - 1e-9) / du).clip(min=0)
        return np.sign(u) * self.dt * (k * v - du * k * (k + 1) / 2.0)

    def rank_of(self, a, x, target, u=None):
        """How far arm a at x still is from its target, for ranking pairs: the field's cost-to-go when its candidates
        were ranked by the field this step (candidates), else the straight distance."""
        rc = (getattr(self, "rank_cost", None) or {}).get(a)
        v = None if rc is None else rc.get(tuple(np.round(x, 6)))
        if v is not None:
            return float(v)
        x = np.asarray(x, float) + (self.stop_ahead(u) if u is not None else 0.0)       # (where it would stop)
        return float(np.linalg.norm(x - np.asarray(target, float)))

    def corridor(self, a, frm, to, q0, n=6):
        """(points, shafts) of arm a along the straight line frm -> to (IK chained from q0; points without IK are
        left out)."""
        pts, shafts, q = [], [], q0
        for s_ in np.linspace(0.0, 1.0, n):
            x = np.round(frm + s_ * (to - frm))
            qn = self.arm[a].ik(x + self.off[a], q) if q is not None else None
            if qn is None:
                continue
            q = qn
            pts.append(x)
            shafts.append(self.shaft(a, qn))
        return pts, shafts

    def clear_margin(self, f, x, qf, lead, lead_pts, lead_shafts):
        """Smallest margin (tips and shafts) between follower f standing at x (joints qf) and the leader anywhere on
        its corridor samples."""
        sf = self.shaft(f, qf)
        out = np.inf
        for xl, sl in zip(lead_pts, lead_shafts):
            P, S = {f: x, lead: xl}, {f: sf, lead: sl}
            out = min(out, min(self.margins(P, S)))
        return out

    def holds(self, a, x):
        """Arm a may stand still at x (its safety controller certifies the zero input there)."""
        safe = self.ctrl[a].safe_inputs(np.asarray(x, float) + self.off[a])
        return bool(len(safe)) and bool(np.any(np.all(np.abs(safe) < 1e-9, axis=1)))

    def clearance_target(self, f, p, leader, lead_target, avoid_dirs=()):
        """Make-way target of follower f: among directions (away from the leader, its own side, up, down, front,
        back, mixes) and distances (coop.clear_step x 1, 1.5, 2), the nearest target off the leader's straight
        corridor by coop.trigger (tips AND shafts, the leader sampled along its straight way to its target); else the
        clearest one. f may stand still there and 2 cells around (certified zero input), reachable by IK. avoid_dirs: directions that already
        stalled."""
        away = _unit(p[f] - p[leader])
        up, front = np.array([0.0, 0.0, 1.0]), np.array([0.0, -1.0, 0.0])
        dirs = [away, OWN_SIDE[f], up, -up, front, -front,
                _unit(away + up), _unit(away - up), _unit(away + front), _unit(away - front),
                _unit(OWN_SIDE[f] + up), _unit(OWN_SIDE[f] - up), _unit(OWN_SIDE[f] + front), _unit(OWN_SIDE[f] - front),
                _unit(front - up), _unit(-front - up)]
        lead_pts, lead_shafts = self.corridor(leader, p[leader], lead_target, self.q[leader])
        if getattr(self.c, "planar", False):                    # one height: make way within the plane
            dirs = [_unit(d * np.array([1.0, 1.0, 0.0])) for d in dirs]
            dirs += [_unit(np.array([np.cos(a), np.sin(a), 0.0])) for a in np.radians(np.arange(0, 360, 30))]
        best, best_key = None, None
        for d in dirs:
            if np.linalg.norm(d) < 1e-9 or any(float(d @ v) > 0.9 for v in avoid_dirs):
                continue
            for k in (1.0, 1.5, 2.0):
                dist = k * self.c.clear_step
                tgt = np.round(p[f] + dist * d)
                room = all(self.holds(f, tgt + e) for e in                # it may stand still there, with room
                           [np.zeros(3)] + [s * 2 * self.ctrl[f].eta[i] * np.eye(3)[i] for i in range(3) for s in (-1, 1)])
                qt = self.arm[f].ik(tgt + self.off[f], self.q[f]) if room else None
                if qt is None:
                    continue
                clear = self.clear_margin(f, tgt, qt, leader, lead_pts, lead_shafts)   # tips AND shafts
                key = (0, dist) if clear >= self.c.trigger else (1, -clear)  # clear enough: shortest; else: clearest
                if best_key is None or key < best_key:
                    best, best_key = (tgt, d), key
        return best if best is not None else (p[f].copy(), np.zeros(3))

    def target_margin(self, t):
        """Margin of the two arms standing at targets t (cached); None if a target has no IK."""
        key = tuple(np.round(np.r_[t["right"], t["left"]], 3))
        if key not in self._tm:
            q = {a: self.arm[a].ik(t[a] + self.off[a], self.arm[a].q_start) for a in ARMS}
            self._tm[key] = None if any(v is None for v in q.values()) else \
                min(self.margins(t, {a: self.shaft(a, q[a]) for a in ARMS}))
        return self._tm[key]

    def slide_back(self, a, p):
        """An arm in contact on a straight segment (blade in the sponge) can give room only along its own line:
        the point coop.clear_step back toward the segment start (None: no such segment)."""
        r = self.R[a]
        if r.done or not r.wp.contact or not (r.wp.straight or r.wp.blade):
            return None
        if r.wp.stroke is not None:     # a supported stroke: it stands in its cut while the other moves (2026-12-22)
            return None
        back = r.seg_from - p[a]
        n = float(np.linalg.norm(back))
        if n < 1.0:
            return None
        return np.round(p[a] + back * min(1.0, self.c.clear_step / n))

    def rejoin(self, a, p):
        """After making way: continue from the nearest of the upcoming free target points (up to and including the next
        one with a contact, a sync, keep, mark or after: those are never skipped). Returns the number of target points
        skipped."""
        r = self.R[a]
        if r.done:
            return 0
        j = r.i
        while j < len(r.wps) - 1 and not (r.wps[j].contact or r.wps[j].sync or r.wps[j].keep or r.wps[j].mark
                                          or r.wps[j].after):
            j += 1
        best = min(range(r.i, j + 1), key=lambda k: float(np.linalg.norm(r.wps[k].p - p[a])))
        if best > r.i:
            r.seg_from = r.wps[best - 1].p.copy()
            if r.wps[best - 1].jaw is not None:
                r.jaw_prev = r.jaw = float(r.wps[best - 1].jaw)
            skipped, r.i, r.dwelt = best - r.i, best, 0
            return skipped
        return 0

    def to_goal(self, a, p):
        """(pairs: scots) Route length (mm) from arm a's tip to its goal in this phase: its next target point with a
        sync tag (a barrier), a one-sided order (mark / after), a hold or a piece's end, else its last; and that point's index."""
        r = self.R[a]
        if r.done:
            return 0.0, len(r.wps) - 1
        j = next((k for k in range(r.i, len(r.wps)) if r.wps[k].sync or r.wps[k].mark or r.wps[k].after
              or r.wps[k].hold is not None or (r.wps[k].piece is not None and (
                  k + 1 == len(r.wps) or r.wps[k + 1].piece != r.wps[k].piece))),
                 len(r.wps) - 1)
        pts = [np.asarray(p[a], float)] + [r.wps[k].p for k in range(r.i, j + 1)]
        return float(sum(np.linalg.norm(np.diff(pts, axis=0), axis=1))), j

    def can_yield(self, a, p):
        if self.sup is not None and a != self.sup["arm"] and (self.sup["mode"] == "moving" or (
                not self.R[a].done and self.R[a].wp.sync == "cleared")):
            return False                    # the knife waiting for its support stays where it is (blade in the cut)
        return (self.R[a].done or not self.R[a].wp.contact) or self.slide_back(a, p) is not None

    def past(self, p, lead, lead_target, fol, fol_target):
        """The follower's straight way to its target keeps clear of the leader's straight way to its target (tips and
        shafts, both sampled)."""
        lead_pts, lead_shafts = self.corridor(lead, p[lead], lead_target, self.q[lead], n=5)
        fol_pts, fol_shafts = self.corridor(fol, p[fol], fol_target, self.q[fol], n=5)
        for xf, sf in zip(fol_pts, fol_shafts):
            for xl, sl in zip(lead_pts, lead_shafts):
                if min(self.margins({fol: xf, lead: xl}, {fol: sf, lead: sl})) < 0.0:
                    return False
        return bool(fol_pts)

    def predicted_margin(self, p, targets, steps):
        """Smallest margin (tip-tip, shaft-shaft) if both arms went straight to their targets at coop.u_max per axis
        for `steps` steps (Franka: predicted peer handoff). Shafts = tip + the constant held-orientation vector."""
        out = np.inf
        x = {a: p[a].astype(float).copy() for a in ARMS}
        step = float(self.c.u_max) * self.dt
        for _ in range(int(steps)):
            for a in ARMS:
                d = targets[a] - x[a]
                x[a] = x[a] + np.clip(d, -step, step)
            tip = tools.gap(self.cfg, x["right"], x["left"]) - self.tip_th - self.c.tip_buffer
            sh = _seg_seg_many(x["right"][None], (x["right"] + self.shaft_v["right"])[None],
                               x["left"], x["left"] + self.shaft_v["left"])[0] - 2 * self.r_shaft \
                - self.shaft_th - self.c.shaft_buffer
            out = min(out, tip, sh)
        return out

    def near(self, x, pt):
        """x at the target point pt: in its target box (coop.target_tol mm per axis, online: the measured tip, SCOTS's
        target set), else exactly (the model's lattice)."""
        if self.tol > 0:
            return bool(np.abs(np.asarray(x, float) - np.asarray(pt, float)).max() <= self.tol + 1e-9)
        return bool(np.allclose(x, pt))

    def at_wp(self, a, p):
        """Arm a at its current target point. Online (coop.target_tol > 0) reach, then stay (SCOTS): it arrives in the
        target box (target_tol) and stays arrived while in the stay box (coop.stay_tol, half a cell): standing there
        (dwell, hold, rendezvous) the measured tip settles after the stop and must not count as having left."""
        r = self.R[a]
        if r.done:
            return False
        if self.tol <= 0:
            return bool(np.allclose(p[a], r.wp.p))
        tol = self.stay_tol if self._arrived.get(a) == r.i else self.tol
        tol = max(tol, float(getattr(r.wp, "pass_tol", 0.0) or 0.0))
        ok = bool(np.abs(np.asarray(p[a], float) - r.wp.p).max() <= tol + 1e-9)
        if ok:
            self._arrived[a] = r.i
        elif self._arrived.get(a) == r.i:
            del self._arrived[a]
        return ok

    def stand_point(self, a, p):
        """Where arm a stands: the target point it is at (in that point's box), else its tip (online: the reach
        tables' targets stay the plan's points, not the measured tip's jitter)."""
        r = self.R[a]
        for pt in ([] if r.done else [r.wp.p]) + [r.seg_from] + ([r.wps[-1].p] if r.wps else []):
            if (np.abs(p[a] - pt).max() <= self.stay_tol + 1e-9) if self.tol > 0 else np.allclose(p[a], pt):
                return np.asarray(pt, float).copy()
        return p[a].copy()

    def holding(self, a, p):
        """Arm a holds (supported strokes): at a point with `hold`, its jaws closed (dwell done)."""
        r = self.R[a]
        return (not r.done) and r.wp.hold is not None and self.at_wp(a, p) and r.dwelt >= r.wp.dwell

    def trail_limit(self, a, p):
        """(TargetPoint.trail) How far along the cut arm a may go now, or None (no limit)."""
        r = self.R[a]
        if r.done or r.wp.trail is None:
            return None
        t_, j, u_entry = r.wp.trail
        rk = self.R[OTHER[a]]
        if rk.done:
            return None
        k1 = next((i for i, x in enumerate(rk.wps) if x.piece == j and x.contact), None)
        if rk.wp.piece == j and k1 is not None and rk.i >= k1:  # slicing piece j (its way in done): up to the blade
            return float(p[OTHER[a]] @ np.asarray(t_, float))
        pk = next((x.piece for x in rk.wps[rk.i:] if x.piece is not None), None)
        if pk is None or pk > j:
            return None                                         # the knife is past piece j
        # not there yet: so far back that the knife can come in to its slice at full speed with the planner's own
        # stopping budget: its way in (from the point before piece j to the slice's start) at
        # least the tool limit + that budget at u_max (delay spread + braking) from this arm at its
        # target, pulled back along the cut
        return self.trail_hold(a, r.wp)

    def trail_hold(self, a, w):
        """(TargetPoint.trail) Arm a's limit along the cut (scalar along t) at its point w of piece j while the knife
        is not on piece j yet: far enough behind the blade's start for the knife's way in (see trail_limit)."""
        t_, j, u_entry = w.trail
        rk = self.R[OTHER[a]]
        key = (j, tuple(w.p))
        self._trail_cache = getattr(self, "_trail_cache", {})
        if key not in self._trail_cache:
            t_ = np.asarray(t_, float)
            k0 = next(i for i, x in enumerate(rk.wps) if x.piece == j)
            k1 = next(i for i in range(k0, len(rk.wps)) if rk.wps[i].contact)         # its way in: up to the slice
            # (the point before piece j only when it is not the end of the last slice: from there the knife's way
            # to this slice is the planner's, not that line across the wax; 2026-12-22, wax_solid without the way back)
            prev = [rk.wps[k0 - 1].p] if k0 > 0 and not rk.wps[k0 - 1].contact else []
            ent = prev + [rk.wps[i].p for i in range(k0, k1)]
            if len(ent) < 2:
                ent = ent * 2
            way = [x0 + (x1 - x0) * f for x0, x1 in zip(ent[:-1], ent[1:]) for f in np.linspace(0.0, 1.0, 9)]
            need = self.tool_need(self.v_run)
            x = w.p - max(0.0, float(w.p @ t_) - float(u_entry)) * t_

            def clear(x):
                if self.joint is None:
                    return min(tools.gap(self.cfg, *((w, x) if a == "left" else (x, w))) for w in way) >= need
                # (pairs: joint, user 2026-12-24: SCOTS places the nozzle) far enough back that SCOTS certifies the
                # knife's whole way in with this arm standing here: every point of it in the slow-escape cells of
                # the relative controller (a certified hold, and a certified move at the plan's speed)
                g1 = self.joint.gap1
                for wk in way:
                    d = wk - x if a == "left" else x - wk
                    c = g1.cell(d)
                    if c is None or g1.avoid[c] or not bool(self.rel_ok(wk if a == "left" else x, d, np.zeros((1, 3)), np.zeros((1, 3)))[0, 0]):
                        return False
                return True
            for _ in range(200):
                if clear(x):
                    break
                x = x - t_
            x = np.round(x * 4.0) / 4.0     # (on the 0.25 mm grid the tips move on, so the arm can be there exactly)
            self._trail_cache[key] = float(x @ t_)
        return self._trail_cache[key]

    def rel_ok(self, p_right, d, Ur, Ul):
        """The relative SCOTS controller's pairs at gap d (coop.shaft_zones: that of the zone of the right tip)."""
        if self.zrel is not None:
            return self.zrel.pairs_ok(p_right, d, Ur, Ul)
        return self.rel.pairs_ok(d, Ur, Ul)

    def rel_in(self, p_right, d):
        return self.zrel.in_domain(p_right, d) if self.zrel is not None else self.rel.in_domain(d)

    def knife_blocked(self, k, a, p, e):
        """(2026-12-23, 10 mm/s) Arm k (the knife) has no move along its cut (direction e) that its safety controller
        and the relative SCOTS controller certify with arm a holding where it is: SCOTS has stopped it. At 10 mm/s the
        relative controller (2.5 mm cells, drift) stops the knife a few mm before the planner's tool limit, so the
        gap test alone never let the gripper leave its backup point (tube_cut stuck at t 19.6 s)."""
        if self.rel is None:
            return False
        U = np.asarray(self.ctrl[k].safe_inputs(p[k] + self.off[k]), float)
        if len(U):                      # forward moves ALONG the cut (its straight line), as the stroke takes them
            a_ = U @ e
            U = U[(a_ > 1e-9) & (np.linalg.norm(U - a_[:, None] * e[None, :], axis=1) < 1e-6)]
        if not len(U):
            return True
        d = p["right"] - p["left"]
        Z = np.zeros((1, 3))
        ok = self.rel_ok(p["right"], d, U, Z) if k == "right" else self.rel_ok(p["right"], d, Z, U)
        return not bool(ok.any())

    def can_escape(self, a, p):
        """(2026-12-23, 10 mm/s) With the other arm still, arm a has a move within the tip-speed cap
        (coop.speed_3d_max) that its safety controller AND the relative SCOTS controller certify at p, other than
        standing. Near the other tool the relative controller certifies only moves apart, often diagonals faster than
        the cap: an arm that stays until then is trapped (tube_cut, the gripper beside the stopped knife)."""
        if self.rel is None:
            return True
        U = np.asarray(self.ctrl[a].safe_inputs(p[a] + self.off[a]), float)
        cap = float(getattr(self.c, "speed_3d_max", 0) or 0)
        if len(U) and cap > 0:
            U = U[np.linalg.norm(U, axis=1) <= cap + 1e-9]
        U = U[np.linalg.norm(U, axis=1) > 1e-9] if len(U) else U
        if not len(U):
            return False
        d = p["right"] - p["left"]
        Z = np.zeros((1, 3))
        ok = self.rel_ok(p["right"], d, U, Z) if a == "right" else self.rel_ok(p["right"], d, Z, U)
        return bool(ok.any())

    def clear_to_leave(self, a, p, w):
        """May arm a leave its hold w for its next hold (w.leave, see TargetPoint)? Decided from the knife's (the other
        arm's) position and the rest of its stroke: the gap and the relative SCOTS controller's domain."""
        kind, c, nxt = w.leave
        k = OTHER[a]
        rk, nxt = self.R[k], np.asarray(nxt, float)
        j0 = rk.i + 1 if not rk.done and self.at_wp(k, p) else rk.i     # (waiting at its stroke's end)
        rest = [] if rk.done else [x.p for x in rk.wps[j0:] if x.stroke == c]
        if kind == "done":      # the knife waits at its cut's end till this arm is up (mark / after), then leaves:
            return not rest     # this arm's way to the next hold is the pair controller's (SCOTS stops it short)
        if rk.done or rk.wp.stroke != c:
            return False                                        # the knife has not begun this stroke yet
        pts, way = [], [p[k]] + rest
        for x0, x1 in zip(way[:-1], way[1:]):
            n = max(1, int(np.linalg.norm(x1 - x0) // 2.0))
            pts += [x0 + (x1 - x0) * t for t in np.linspace(0.0, 1.0, n + 1)]
        pts = pts or [p[k]]
        hc = getattr(self.c, "hold_clear", None)   # (default: the planner's tool limit + stopping budget at u_max, as
        need = (self.tip_th + float(hc) if hc is not None else      # for the trailing hold-back)
                self.tool_need(self.v_run))
        for x in pts:
            pr, pl = (x, nxt) if k == "right" else (nxt, x)
            if tools.gap(self.cfg, pr, pl) < need:
                return False
            if self.rel is not None and not self.rel_in(pr, pr - pl):
                return False
        if self.joint is not None:
            # (pairs: joint, user 2026-12-24: "never cutting without support"; the gripper lets go EARLIER) it leaves
            # once SCOTS certifies its next hold with the knife standing where it is: standing there (the relative
            # controller, both still, in the slow-escape cells) and the way there with the knife still (the gap
            # reach for one arm standing reaches it from here)
            def hold_ok(xk):
                d_hold = xk - nxt if k == "right" else nxt - xk
                d_now = xk - p[a] if k == "right" else p[a] - xk
                if not bool(self.rel_ok(xk if k == "right" else nxt, d_hold, np.zeros((1, 3)), np.zeros((1, 3)))[0, 0]):
                    return False
                g1 = self.joint.gap1
                c = g1.cell(d_hold)
                if c is None or g1.avoid[c]:            # (a hold in the slow-escape cells: the gap reach's own target)
                    return False
                return g1.here(d_hold, d_now) < 30000
            # as soon as that holds (tube_cut: the knife ~36 mm past the next hold, y >= 86 for the hold at y 50): the
            # knife has cut up to there under this hold and cuts the rest under the next one
            return hold_ok(p[k])
        # and as late as possible: once the knife's next step along its cut would bring it within that gap of this
        # arm here (SCOTS would stop it there anyway): it has cut as far as it can, the most room at the next hold
        step_k = rk.wp.p - p[k]
        L = float(np.linalg.norm(step_k))
        if L > 1e-6:
            ahead = p[k] + step_k * min(1.0, rk.wp.step / L)
            pr, pl = (ahead, p[a]) if k == "right" else (p[a], ahead)
            if tools.gap(self.cfg, pr, pl) >= need and not self.knife_blocked(k, a, p, step_k / L) \
                    and self.can_escape(a, {k: ahead, a: p[a]}):
                return False
        if kind == "rest" and self.rel is not None:
            # the knife stops where it is once this arm lets go (it cuts only while held): the relative SCOTS
            # controller must certify this arm's whole way to its next hold past the stopped knife (some speed <= 30
            # mm/s along each leg, the knife still), else the arm stalls on the way (a knife ~32 mm behind the tube's
            # start let the gripper reach 2 mm over it, then refused the last 2 mm)
            # (only its straight legs: a free leg's way is SCOTS's, around the knife, 2026-12-22)
            ra = self.R[a]
            way, straight = [p[a]], []
            for x in ra.wps[ra.i + 1:]:
                way.append(np.asarray(x.p, float))
                straight.append(bool(x.straight))
                if x.hold is not None:
                    break
            for x0, x1, st in zip(way[:-1], way[1:], straight):
                L = float(np.linalg.norm(x1 - x0))
                if L < 1e-6 or not st:
                    continue
                e = (x1 - x0) / L
                U = np.array([e * s for s in float(self.c.u_max) * np.array([1.0, 2.0, 3.0]) / 3.0])   # (10, 20, 30 at 30)
                for t in np.linspace(0.0, 1.0, max(1, int(L // 2.0)) + 1):
                    q = x0 + (x1 - x0) * t
                    d = p[k] - q if k == "right" else q - p[k]
                    Ur, Ul = (np.zeros((1, 3)), U) if k == "right" else (U, np.zeros((1, 3)))
                    if not self.rel_ok(p[k] if k == "right" else q, d, Ur, Ul).any():
                        return False
        return True

    ROLL_LIMIT = 290.0          # deg: the instrument node's roll limit (instrument_cmd.LIMITS, 300) less 10

    def _edge_rolls(self):
        """(coop.edge_roll, 2027-01-02, user: "ensure that the blade direction is in the direction of the cut so that
        the sharp side actually cuts"; "roll about shaft"; corners in the material: "roll in place") the knife's
        instrument roll for every target point: on a cut (a contact point) the roll that faces the blade's sharp edge
        (Arm.edge, -y4) into the cut's direction, at the pose of the cut's middle (the shaft through its port); on the
        way to a cut (a point without contact) the next cut's; after the last cut 0 (straight). The blade lies along
        the shaft (straight wrist), so the edge faces the cut's part across the shaft and the blade moves in its own
        plane, edge first (a slicing angle where the cut runs along the shaft's lean). The roll turns at coop.roll_rate
        deg/s; the knife moves onto a cut only with its roll there (plan: it stands while it rolls, at a corner in the
        material too). Each roll is the one nearest the last within the node's limits."""
        for a in ARMS:
            if self.cfg.arms[a].get("instrument") != "knife":
                continue
            arm = self.arm[a]
            if arm.pivot is not None and arm.pivot.blade_R is not None:
                continue                                    # (a blade held in the world, wax_layers: its own angles)
            from .arm import roll_ok
            if not roll_ok(arm.theta_held):
                raise ValueError(f"coop.edge_roll: the {a} wrist is bent ({np.degrees(arm.theta_held).round(1).tolist()}"
                                 " deg): a roll would move its tip")
            r = self.R[a]
            prev, rolls = r.seg_from.copy(), []
            for w in r.wps:
                if not w.contact:
                    rolls.append(None)
                else:
                    d = w.p - prev
                    q = arm.ik((w.p + prev) / 2.0 + self.off[a], arm.q_start)
                    if q is None:
                        q = arm.ik(w.p + self.off[a], arm.q_start)
                    if q is None or not np.linalg.norm(d) > 1e-9:
                        rolls.append(None)
                    else:
                        e0, z = arm.edge(q, 0.0)
                        e90, _ = arm.edge(q, 90.0)
                        dn = d / np.linalg.norm(d)
                        # (a way in mostly along the blade, tip first: rope_cut's down into the block, |d across| 0.10:
                        # no edge to face, the next cut's roll; else a roll at its corner in the material)
                        if np.linalg.norm(dn - (dn @ z) * z) < 0.5:
                            rolls.append(None)
                            w.roll_free = True      # (it rolls on the way, toward the next cut's roll)
                        else:
                            rolls.append(float(np.degrees(np.arctan2(e90 @ d, e0 @ d))))
                prev = w.p
            nxt = 0.0                                       # (after the last cut: straight again)
            for i in range(len(rolls) - 1, -1, -1):
                if rolls[i] is None or not r.wps[i].contact:
                    rolls[i] = nxt if rolls[i] is None else rolls[i]
                nxt = rolls[i] if r.wps[i].contact else nxt
            # each roll's turn (x + 360 k within the node's limits) for the least turning in all, from straight and
            # back (a nearest-one choice turned 281 deg at a corner of margin_excision's square)
            C = [[x + 360.0 * k for k in range(-2, 3) if abs(x + 360.0 * k) <= self.ROLL_LIMIT] for x in rolls]
            cost, back = [abs(v) for v in C[0]], []
            for i in range(1, len(C)):
                b = [int(np.argmin([cost[j] + abs(v - u) for j, u in enumerate(C[i - 1])])) for v in C[i]]
                cost = [cost[b[m]] + abs(v - C[i - 1][b[m]]) for m, v in enumerate(C[i])]
                back.append(b)
            k = int(np.argmin(cost))
            pick = [k]
            for b in reversed(back):
                k = b[k]
                pick.append(k)
            for w, c_, k in zip(r.wps, C, reversed(pick)):
                w.roll = float(c_[k])
            self.log(f"  coop: edge roll ({NAMES[a]}): " + ", ".join(f"{w.roll:.0f}" for w in r.wps) + " deg")

    def _roll_step(self, a, waiting):
        """(coop.edge_roll) the roll toward the arm's target point's; the knife stands while it turns before a cut."""
        r = self.R[a]
        tgt = 0.0 if r.done else r.wp.roll
        if tgt is None:
            return
        step = float(getattr(self.c, "roll_rate", 15.0)) * self.dt
        new = r.roll + float(np.clip(tgt - r.roll, -step, step))
        r.roll_held = r.roll_held + 1 if abs(new - r.roll) < 1e-9 else 0
        r.roll = new
        from .arm import set_roll
        set_roll(a, r.roll)
        settle = int(round(float(getattr(self.c, "roll_settle", 0.5)) / self.dt))
        self._rolling = getattr(self, "_rolling", {})
        self._rolling[a] = False
        if not r.done and r.wp.contact and not r.wp.roll_free and (abs(r.roll - tgt) > 1e-6 or r.roll_held < settle):
            waiting[a] = True
            self._rolling[a] = True     # (the planner's stall rule counts it as progress, as a dwell)
        elif r.done and (abs(r.roll) > 1e-6 or r.roll_held == 0):
            self._rolling[a] = True     # (finished: turning back to straight before the end, see plan)

    def _edge_check(self, a, p, q, u):
        """(coop.edge_roll) how the sharp edge faces the knife's move on a cut: cos(edge, move), per target point,
        inside the cut (more than 2 mm from both its ends: there the knife settles into its start and lifts out)."""
        r = self.R[a]
        if r.done or not r.wp.contact or r.wp.roll is None or r.wp.roll_free or not np.linalg.norm(u) > 1e-9:
            return
        L = float(np.linalg.norm(r.wp.p - r.seg_from))
        s_ = float((np.asarray(p, float) - r.seg_from) @ (r.wp.p - r.seg_from)) / max(L, 1e-9)
        if not 2.0 < s_ < L - 2.0:
            return
        e, z = self.arm[a].edge(q, r.roll)
        un = np.asarray(u, float) / np.linalg.norm(u)
        c_ = self.edge_log.setdefault((a, r.i), [r.seg_from.tolist(), r.wp.p.tolist(), 1.0, 0.0, 0, 1.0])
        c_[2] = min(c_[2], float(e @ un))
        c_[3] += float(e @ un)
        c_[4] += 1
        x4 = np.cross(z, e)                                 # the flat face's normal (up to sign)
        c_[5] = min(c_[5], 1.0 - abs(float(x4 @ un)))

    def advance(self, p):
        """Arrive, dwell, rendezvous, advance (twice: a tag reached by one arm releases the other at once)."""
        R = self.R
        for a in ARMS:                                  # finished, then made way: back to its last point
            r = R[a]
            if r.done and r.wps and not (np.abs(p[a] - r.wps[-1].p).max() <= self.stay_tol + 1e-9 if self.tol > 0
                                         else self.near(p[a], r.wps[-1].p)):     # (online: its stay box)
                r.i, r.dwelt = len(r.wps) - 1, r.wps[-1].dwell
                r.seg_from = p[a].copy()
        for _ in range(2):
            for a in ARMS:
                r, o = R[a], R[OTHER[a]]
                while not r.done and self.at_wp(a, p):
                    w = r.wp
                    if w.sync:
                        r.reached.add(w.sync)
                    if w.mark:
                        r.reached.add(w.mark)
                    if r.dwelt < w.dwell or (w.sync and w.sync not in o.reached and not o.done) or (
                            w.after and w.after not in o.reached and not o.done) or (
                            w.leave is not None and not self.clear_to_leave(a, p, w)):
                        break
                    if w.jaw is not None:
                        r.jaw = float(w.jaw)
                    r.seg_from, r.i, r.dwelt, r.jaw_prev = w.p.copy(), r.i + 1, 0, r.jaw

    # ------------------------------------------------------------------ the game
    def plan(self, feedback=None):
        """feedback (online, nova2scots/online.py): called after every step with (time, {arm: input}); it sends the
        inputs to the robots, waits one step and returns {arm: (measured tip, task frame mm, measured joints)}, or None
        to stop. Online the state every step is the MEASURED tips (SCOTS's closed loop: each move from the cell the
        tips are in; an arm has arrived when it is in its target point's box, coop.target_tol)."""
        c, dt, R = self.c, self.dt, self.R
        max_steps = int(round(float(c.max_s) / dt))
        p = {a: R[a].seg_from.copy() for a in ARMS}
        q = {a: self.arm[a].ik(p[a] + self.off[a], self.arm[a].q_start) for a in ARMS}
        for a in ARMS:
            if q[a] is None:
                raise RuntimeError(f"coop: no IK at the {NAMES[a]} start {p[a].tolist()}")
        s = {a: self.shaft(a, q[a]) for a in ARMS}
        self.q = q                                              # (the same dict, updated every step)
        self.p_now, self.s_now = p, s
        self.shaft_v = {a: s[a][1] - s[a][0] for a in ARMS}    # held orientation: shaft = tip + constant vector
        nodes = {a: [p[a].copy()] for a in ARMS}
        self.u_prev = {a: np.zeros(3) for a in ARMS}
        self.u_age = {a: 99 for a in ARMS}
        jaws = {a: [R[a].jaw] for a in ARMS}
        rolls = {a: [R[a].roll] for a in ARMS}
        us = {a: [] for a in ARMS}
        roles, clear_t, clear_d, stalled_dirs, still = None, None, None, [], 0
        best = {}                                   # (pairs: scots) per arm: (target point, target) -> nearest so far
        events, self.trace = [], []
        self.events = events
        leader_steps = {a: 0 for a in ARMS}
        both_moving = held_steps = 0
        self._tm = {}
        for k in range(max_steps):
            now = round(k * dt, 2)
            self.advance(p)
            if self.sup is not None:
                self.support_step(p, now, events)
                self.advance(p)
            if all(R[a].done for a in ARMS) and not (getattr(c, "edge_roll", False) and any(
                    abs(R[a].roll) > 1e-6 for a in ARMS if any(w.roll is not None for w in R[a].wps))):
                break       # (coop.edge_roll: both stand until the knife's blade is straight again: tube_cut_free_end's
            at = {a: self.at_wp(a, p) for a in ARMS}                # wrist turns next, from straight)
            waiting = {a: R[a].done or at[a] for a in ARMS}         # dwelling, at a rendezvous, or finished
            for a in ARMS:                                          # a supported stroke: only while the other holds
                if not R[a].done and R[a].wp.stroke is not None and not R[a].wp.pull and not self.holding(OTHER[a], p):
                    waiting[a] = True
            if getattr(c, "edge_roll", False):                      # the knife's blade turned into its next cut
                for a in ARMS:
                    if any(w.roll is not None for w in R[a].wps):
                        self._roll_step(a, waiting)
            if getattr(c, "after_where_it_is", False):
                # (coop.after_where_it_is, user 2026-12-24, wax_layers: "the knife stays at the end of its cut until
                # the nozzle has cleaned that strip") a target point with `after` is not headed for until the other
                # arm has reached its mark: the arm stands where it is (the end of its last cut), not at that point
                # (on its way there the knife ran into the nozzle's sweep, and the right of way sent it back)
                # Not held still: its target is that spot, and the joint SCOTS move may take it off it to make room
                # (the nozzle's strip end, 30 mm from the knife standing at its cut's end, was not certified)
                self._stay = getattr(self, "_stay", {})
                for a in ARMS:
                    w, o = R[a].wp, R[OTHER[a]]
                    if not R[a].done and w.after and w.after not in o.reached and not o.done:
                        self._stay.setdefault((a, R[a].i), self.stand_point(a, p))
                    else:
                        self._stay.pop((a, R[a].i), None)
            contact = {a: (not R[a].done) and R[a].wp.contact for a in ARMS}
            m_tip, m_sh = self.margins(p, s)
            margin = min(m_tip, m_sh)
            if roles is not None and (R[roles[0]].done or (at[roles[0]] and self.rel is None) or (
                    R[roles[0]].i != roles[2] if self.rel is None else R[roles[0]].i > roles[2] or (
                        at[roles[0]] and R[roles[0]].i == roles[2]))):
                # (pairs: scots: the leader keeps the right of way until it is at its goal of this phase, to_goal)
                events.append({"t": now, "event": "release", "leader": roles[0]})
                if self.slide_back(roles[1], p) is None and self.rejoin(roles[1], p):
                    events.append({"t": now, "event": "rejoin", "arm": roles[1], "at": R[roles[1]].wp.p.tolist()})
                    at = {a: self.at_wp(a, p) for a in ARMS}
                    waiting = {a: R[a].done or at[a] for a in ARMS}
                    contact = {a: (not R[a].done) and R[a].wp.contact for a in ARMS}
                roles, clear_t, stalled_dirs = None, None, []
                # (2026-12-26, tube_cut: the knife, back from making way, was "stuck" while it moved toward its
                # target, still further from it than before it made way) the stuck test starts fresh
                best, still = {}, 0
            route_t = {a: R[a].target(p[a]) for a in ARMS}
            for (a, i), x in getattr(self, "_stay", {}).items():   # (coop.after_where_it_is)
                if R[a].i == i:
                    route_t[a] = x.copy()
            for a in ARMS:                      # trailing: the target pulled back along the cut to the blade
                lim = self.trail_limit(a, p)
                if lim is not None:
                    t_ = np.asarray(R[a].wp.trail[0], float)
                    over_t = float(route_t[a] @ t_) - lim
                    if over_t > 0.0:
                        route_t[a] = route_t[a] - over_t * t_
                        if np.linalg.norm(p[a] - route_t[a]) < 1.5 and self.joint is None:
                            # (pairs: joint: not fixed there; where it stands is SCOTS's, the joint reach. 2026-12-24
                            # wax: its held-back spot and the knife's slice start are not certified together)
                            waiting[a] = True       # there (held back): it STANDS (else it rocked +-1.5 mm about
                                                    # it and the runtime's tracking turned that into 20 mm/s moves)
            tm = self.target_margin(route_t)                    # the targets themselves are no conflict
            trigger = float(c.trigger) if tm is None else min(float(c.trigger), max(0.0, 0.5 * tm))
            targets = dict(route_t)
            weights = {a: 1.0 for a in ARMS}

            def conflict():
                best = {}
                for a in ARMS:
                    cand = self.candidates(a, p[a], q[a], route_t[a], R[a].wp, hold_only=waiting[a])
                    if not cand:
                        return True
                    best[a] = cand[0]
                g = min(self.margins({a: best[a][1] for a in ARMS}, {a: best[a][3] for a in ARMS}))
                # (elect_on_conflict, user 2026-12-23: "we have the 20mm limit for a reason, not for u to add
                # additional distance") a conflict only where the limits (+ the stopping budget) would not hold
                if g < 0.0 or (not elect_rel and g < trigger and g < margin - 1e-6):
                    return True
                h = int(round(float(getattr(c, "predict_s", 0) or 0) / dt))   # look ahead: elect before moving
                if h and not any(waiting.values()) and not elect_rel:   # (elect_rel: no straight-line guess: its
                    # fixed-direction shafts ignore the RCM pivot and saw clashes the certified moves never had)
                    gp = self.predicted_margin(p, route_t, h)
                    return gp < 0.0 and gp < margin - 1e-6
                return False

            # (pairs: scots) coop.elect_on_conflict (user 2026-12-23: "if they conflict or get stuck we assign leader
            # as the one closer to its target"): the right of way also on a predicted conflict, not only when stuck
            elect_rel = self.rel is not None and bool(getattr(c, "elect_on_conflict", False)) and self.joint is None
            if roles is None and (self.rel is None or elect_rel) and conflict():
                movers = [a for a in ARMS if not waiting[a]]
                if any(contact[a] for a in movers):
                    movers = [a for a in movers if contact[a]]
                if movers:
                    goal = {a: self.to_goal(a, p) for a in ARMS} if elect_rel else None
                    lead = min(movers, key=lambda a: goal[a][0] if elect_rel else float(np.linalg.norm(p[a] - route_t[a])))
                    if self.can_yield(OTHER[lead], p):              # (else: the pair search alone)
                        roles, clear_t = (lead, OTHER[lead], goal[lead][1] if elect_rel else R[lead].i), None
                        events.append({"t": now, "event": "elect", "leader": lead, "rule": "closest to its target",
                                       "to_target_mm": {a: round(float(np.linalg.norm(p[a] - route_t[a])), 1) for a in ARMS},
                                       "margin_mm": round(margin, 1)})
            yield_ = None
            if roles is not None:
                lead, fol = roles[0], roles[1]
                weights[lead] = float(c.leader_weight)
                slide = self.slide_back(fol, p)
                if slide is not None:                               # blade in the sponge: back along its own cut
                    if clear_t is None or not np.allclose(clear_t, slide):
                        events.append({"t": now, "event": "make_way", "arm": fol, "target": slide.tolist(),
                                       "how": "slides back along its cut"})
                    clear_t, clear_d = slide, None
                elif self.rel is not None and clear_t is None:
                    # (pairs: scots) the other makes way by going back where it waits (its route's start: clear of
                    # the other's work by the task's layout), until the leader is at its goal
                    clear_t, clear_d = R[fol].start.copy(), None
                    events.append({"t": now, "event": "make_way", "arm": fol, "target": clear_t.tolist(),
                                   "how": "back where it waits"})
                elif self.rel is None and (clear_t is None or (np.linalg.norm(p[fol] - clear_t) < 1.5 and
                                                               margin < c.release)):
                    clear_t, clear_d = self.clearance_target(fol, p, lead, route_t[lead], stalled_dirs)
                    events.append({"t": now, "event": "make_way", "arm": fol, "target": clear_t.tolist()})
                if self.rel is not None or not (margin >= c.release and self.past(p, lead, route_t[lead], fol,
                                                                               route_t[fol])):
                    targets[fol] = clear_t          # (pairs: scots: until the leader is at its goal)
                    yield_ = fol
            # (2026-12-24, plan at 7.5 mm/s per axis) each arm offers its best rel_candidates moves toward its target;
            # when no pair of those is certified (or only both standing while one may go): ALL of its SCOTS-certified
            # moves, up to the hardware cap (see candidates: _wide)
            chosen, widest = None, None
            if self.joint is not None:                              # (pairs: joint) the joint SCOTS move
                chosen = self.joint.step(self, p, q, s, targets, waiting)
                if chosen is None:                                  # no certified joint move: both hold, if certified
                    bad = [a for a in ARMS if not np.any(np.all(np.abs(
                        self.ctrl[a].safe_inputs(p[a] + self.off[a])) < 1e-9, axis=1))]
                    if bad:
                        raise RuntimeError(f"coop: at t {now} s no certified joint move and no certified hold for "
                                           f"the {NAMES[bad[0]]} at {p[bad[0]].tolist()}")
                    held_steps += 1
                    chosen = {a: (np.zeros(3), p[a].copy(), q[a], s[a]) for a in ARMS}
            for wide in (() if self.joint is not None else (False, True) if self.rel is not None else (False,)):
                self._wide = wide
                cand = {}
                for a in ARMS:
                    if a == yield_ and self.slide_back(a, p) is not None:     # along its own cut line, sponge speed
                        cand[a] = self.candidates(a, p[a], q[a], targets[a], TargetPoint(targets[a], self.step_mm, straight=True))
                    elif a == yield_:
                        cand[a] = self.candidates(a, p[a], q[a], targets[a], None, cap=c.u_max)
                    else:
                        cand[a] = self.candidates(a, p[a], q[a], targets[a], R[a].wp, hold_only=waiting[a])
                    if not cand[a]:                                     # no hold certified here: stay close
                        cand[a] = self.candidates(a, p[a], q[a], targets[a], None, cap=10.0)
                for a in ARMS:                                          # trailing: never ahead of the blade
                    lim = self.trail_limit(a, p)
                    if lim is not None:
                        t_ = np.asarray(R[a].wp.trail[0], float)
                        top = max(float(p[a] @ t_), lim) + 0.5
                        kept = [x for x in cand[a] if float(x[1] @ t_) <= top or np.all(np.abs(x[0]) < 1e-9)]
                        cand[a] = kept or [x for x in cand[a] if np.all(np.abs(x[0]) < 1e-9)] or cand[a]
                pairs = []
                for cr in cand["right"]:
                    for cl in cand["left"]:
                        cost = sum(weights[a] * self.rank_of(a, x[1], targets[a], x[0]) + c.effort * float(np.linalg.norm(x[0]))
                                   for a, x in (("right", cr), ("left", cl)))
                        pairs.append((cost, cr, cl))
                pairs.sort(key=lambda x: x[0])
                chosen, widest = None, None
                if self.rel is not None:
                    # SCOTS (relative controller) certifies every pair; of the certified pairs the one with the most
                    # progress of both arms toward their targets (the order above). The shafts (vs each other, the camera,
                    # the pole) are not in the tip specifications: their margin still has to hold.
                    d = p["right"] - p["left"]
                    ok = self.rel.pairs_ok(d, [x[0] for x in cand["right"]], [x[0] for x in cand["left"]])
                    ir = {id(x): i for i, x in enumerate(cand["right"])}
                    il = {id(x): i for i, x in enumerate(cand["left"])}
                    pairs = [pr for pr in pairs if ok[ir[id(pr[1])], il[id(pr[2])]]]
                    self.rel_stats["pairs_certified"] += len(pairs)
                    self.rel_stats["pairs_refused"] += int(ok.size - ok.sum())
                    if not pairs and not self.rel.in_domain(d):
                        raise RuntimeError(f"coop: the tips' relative position {d.tolist()} is outside the relative "
                                           f"controller's certified domain")
                # 2026-12-22 (wax_layers, the nozzle trailing the blade as close as SCOTS certifies): a pair must also keep
                # the planner's own stopping budget between the tools (stop_margin: >= 20 mm + the delay spread + the
                # braking distance at the closing speed, on the tips tau ahead), and every shaft / housing case its budget
                # at the pair's planned velocities (margins(u=...)): SCOTS keeps the distances itself, the runtime monitors
                # (the backup) then have nothing to stop. Before, the run held both arms 0.5 s where the plan passed the
                # monitors' limits at rest but not at speed. coop.stop_clear: false = the limits + buffers alone
                stop_on = self.stop_clear
                mon_m = (self.stop_margin(p["right"], p["left"], self.u_prev["right"], self.u_prev["left"])
                         if self.rel is not None and stop_on else None)
                if stop_on:             # the margins now at the current velocities (what a pair may not make worse)
                    m_tip, m_sh = self.margins(p, s, self.u_prev)
                    margin = min(m_tip, m_sh)
                uv = (lambda cr, cl: {"right": cr[0], "left": cl[0]}) if stop_on else (lambda cr, cl: None)
                for _, cr, cl in (pairs if self.rel is not None else pairs[: int(c.pair_tests)]):
                    if self.rel is not None:
                        tp, sh = self.margins({"right": cr[1], "left": cl[1]}, {"right": cr[3], "left": cl[3]}, uv(cr, cl))
                        # the relative model's chain is approximate (rcm): the real tool gap is checked too
                        nxt_m, now_v = [tp, sh], [m_tip, m_sh]
                        if mon_m is not None:   # and the tools' stopping budget (delay spread + braking), see stop_clear
                            nxt_m.append(self.stop_margin(cr[1], cl[1], cr[0], cl[0]))
                            now_v.append(mon_m)
                        sh = min(nxt_m)
                        # each margin on its own: kept, or (already short) not made worse. 2026-12-23: the min of all
                        # let one margin shrink while another was short (wax, no wait spot: the shafts 14.7 -> 4.9 mm
                        # while the tools' stopping budget was short), so the arms jammed before the right of way
                        if all(v >= 0.0 or (w < 0.0 and v >= w - 1e-6) for v, w in zip(nxt_m, now_v)):
                            chosen = {"right": cr, "left": cl}
                            break
                        if widest is None or sh > widest[0]:
                            widest = (sh, cr, cl)
                        continue
                    mn = min(self.margins({"right": cr[1], "left": cl[1]}, {"right": cr[3], "left": cl[3]}, uv(cr, cl)))
                    if mn >= 0.0 or (margin < 0.0 and mn >= margin - 1e-6):
                        chosen = {"right": cr, "left": cl}
                        break
                    if widest is None or mn > widest[0]:
                        widest = (mn, cr, cl)
                if chosen is not None and (wide or any(np.any(np.abs(chosen[a][0]) > 1e-9) for a in ARMS) or all(
                        waiting[a] or (at[a] and R[a].dwelt < R[a].wp.dwell) for a in ARMS)):
                    break       # (a pair that moves, or both meant to stand; "both stand" while one may go: all moves)
            self._wide = False
            if chosen is None:                                      # nobody may move safely: both hold
                hold_ok = all(any(np.all(np.abs(x[0]) < 1e-9) for x in cand[a]) for a in ARMS)
                if hold_ok or widest is None:
                    if not hold_ok:
                        # (2026-12-22) a hold no SCOTS safety controller certifies (an arm at the edge of its domain,
                        # where it has to keep moving) and no certified pair: plan.check refuses such a plan anyway
                        # ("uncertified sub-steps"); fail this ranking here, so that the next (the cost-to-go fields,
                        # around the uncut wax) gets its turn (wax_layers, knife_back planner: the straight ranking
                        # stood the knife 24 s in the far corner behind the wax, where it may not stand)
                        bad = [a for a in ARMS if not np.any(np.all(np.abs(
                            self.ctrl[a].safe_inputs(p[a] + self.off[a])) < 1e-9, axis=1))]
                        if bad:
                            raise RuntimeError(f"coop: at t {now} s no certified move and no certified hold for the "
                                               f"{NAMES[bad[0]]} at {p[bad[0]].tolist()}")
                    held_steps += 1
                    chosen = {a: (np.zeros(3), p[a].copy(), q[a], s[a]) for a in ARMS}
                else:               # 2026-11-27: a hold is NOT certified here for one arm (edge of its domain): the
                    chosen = {"right": widest[1], "left": widest[2]}    # certified pair that keeps the widest margin
            moving = [a for a in ARMS if np.any(np.abs(chosen[a][0]) > 1e-9)]
            dwelling = any(at[a] and R[a].dwelt < R[a].wp.dwell for a in ARMS) or any(
                getattr(self, "_rolling", {}).values())        # (coop.edge_roll: the knife rolling before a cut)
            if self.rel is None:
                still = 0 if (moving or dwelling) else still + 1    # nobody moves (held, or a local minimum)
            else:
                # (pairs: scots) stuck = nobody gets closer to its target: two arms each giving way by a cell and
                # coming back (a 1 mm jitter, 2026-12-19) are stuck too, though both move
                gain = dwelling
                hv = getattr(self.joint, "last_here", None) if self.joint is not None else None
                if hv is not None:
                    # (2026-12-31) and SCOTS's own progress: the joint step's steps-to-go (its reach tables' value
                    # where the tips are) lower than ever for these targets. A way around the other arm first leads
                    # away from the target (tube_cut, the gripper around the waiting knife): by distance alone that
                    # was "stuck" after flip_after_s
                    key_j = tuple((R[a].i, tuple(np.round(np.asarray(targets[a], float), 1))) for a in ARMS)
                    if key_j not in best.get("joint", {}) or hv < best["joint"][key_j]:
                        best.setdefault("joint", {})[key_j] = hv
                        gain = True
                if getattr(c, "stuck_sum", False):
                    # 2026-12-28 (tube_cut, the knife and the gripper swapping ends along the block): progress counts
                    # for both arms together (the sum of their distances to their targets), so one arm closing in
                    # while it pushes the other back from its target is stuck too
                    key = tuple((R[a].i, tuple(np.round(np.asarray(targets[a], float), 1))) for a in ARMS)
                    d = sum(float(np.linalg.norm(chosen[a][1] - np.asarray(targets[a], float))) for a in ARMS)
                    if key not in best.get("sum", {}) or d < best["sum"][key] - 0.5:
                        best.setdefault("sum", {})[key] = d
                        gain = True
                for a in ARMS if not getattr(c, "stuck_sum", False) else ():
                    key = (R[a].i, tuple(np.round(np.asarray(targets[a], float), 1)))
                    d = float(np.linalg.norm(chosen[a][1] - np.asarray(targets[a], float)))
                    if key not in best.get(a, {}) or d < best[a][key] - 0.5:
                        best.setdefault(a, {})[key] = d
                        gain = True
                still = 0 if gain else still + 1
            if still * dt >= c.flip_after_s:
                still = 0
                if roles is None:
                    movers = [a for a in ARMS if not waiting[a] and self.can_yield(OTHER[a], p)]
                    if not movers:
                        raise RuntimeError(f"coop: stuck at t {now} s with no arm able to make way (both waiting or "
                                           f"in contact; knife at {p['right'].tolist()}, gripper at {p['left'].tolist()}; points "
                                           f"{ {a: R[a].i for a in ARMS} }, targets "
                                           f"{ {a: np.round(np.asarray(targets[a], float), 1).tolist() for a in ARMS} }, waiting {dict(waiting)})")
                    if self.rel is None:
                        lead = min(movers, key=lambda a: float(np.linalg.norm(p[a] - route_t[a])))
                        roles = (lead, OTHER[lead], R[lead].i)
                        events.append({"t": now, "event": "elect", "leader": lead, "rule": "stall"})
                    else:   # user 2026-12-18: when stuck, the robot closest to its goal goes first (its phase's goal)
                        goal = {a: self.to_goal(a, p) for a in ARMS}
                        lead = min(movers, key=lambda a: goal[a][0])
                        roles = (lead, OTHER[lead], goal[lead][1])
                        events.append({"t": now, "event": "elect", "leader": lead, "rule": "stuck: closest to its goal",
                                       "to_goal_mm": {a: round(goal[a][0], 1) for a in ARMS}})
                elif clear_d is not None and len(stalled_dirs) < 2:
                    stalled_dirs.append(clear_d)
                    events.append({"t": now, "event": "stall: new way out", "arm": roles[1]})
                elif not waiting[roles[1]] and self.can_yield(roles[0], p):   # re-elect after a proven-empty game
                    events.append({"t": now, "event": "flip", "leader": roles[1]})
                    roles, stalled_dirs = (roles[1], roles[0], R[roles[1]].i if self.rel is None else
                                           self.to_goal(roles[1], p)[1]), []
                else:
                    raise RuntimeError(f"coop: stuck at t {now} s: the {NAMES[roles[0]]} cannot pass and the "
                                       f"{NAMES[roles[1]]} found no way out (knife {p['right'].tolist()}, "
                                       f"gripper {p['left'].tolist()}; points { {a: R[a].i for a in ARMS} } of "
                                       f"{ {a: len(R[a].wps) for a in ARMS} }, targets "
                                       f"{ {a: np.round(np.asarray(targets[a], float), 1).tolist() for a in ARMS} }, "
                                       f"waiting {dict(waiting)})")
                clear_t = None
            both_moving += len(moving) == 2
            if roles is not None:
                leader_steps[roles[0]] += 1
            self.trace.append((now, {a: chosen[a][1].tolist() for a in ARMS}, roles and roles[:2],
                               {a: np.asarray(targets[a]).tolist() for a in ARMS}, round(m_tip, 1), round(m_sh, 1)))
            for a in ARMS:
                u, pn, qn, sn = chosen[a]
                r = R[a]
                if at[a] and r.dwelt < r.wp.dwell and np.allclose(pn, p[a]):
                    r.dwelt += 1
                    if r.wp.jaw is not None:                        # the jaws move during the dwell
                        r.jaw = r.jaw_prev + (float(r.wp.jaw) - r.jaw_prev) * r.dwelt / r.wp.dwell
                elif not r.done and r.wp.jaw is not None and r.wp.dwell == 0:
                    tot = float(np.max(np.abs(r.wp.p - r.seg_from))) or 1.0
                    rest = float(np.max(np.abs(r.wp.p - pn)))
                    r.jaw = r.jaw_prev + (float(r.wp.jaw) - r.jaw_prev) * float(np.clip(1.0 - rest / tot, 0.0, 1.0))
                us[a].append(u.copy())
                if getattr(c, "edge_roll", False):
                    self._edge_check(a, p[a], q[a], u)
                self.u_age[a] = self.u_age[a] + 1 if np.allclose(u, self.u_prev[a]) else 1
                self.u_prev[a] = u.copy()
                if self.blade_n[a] is not None:              # the plane the blade entered the sponge on
                    if not self.in_sponge(pn)[0]:
                        self.anchor[a] = None
                    elif self.anchor[a] is None:
                        self.anchor[a] = p[a].copy()
                p[a], q[a], s[a] = pn, qn, sn
                if self.wax is not None and self.wax_hit(a, pn)[0]:
                    self.wax["inside_steps"][a] += 1
                if self.blk is not None and self.blk_hit(a, pn)[0]:
                    self.blk["inside_steps"][a] += 1
                nodes[a].append(pn.copy())
                jaws[a].append(r.jaw)
                rolls[a].append(r.roll)
            if feedback is not None:
                meas = feedback(round(now + dt, 2), {a: chosen[a][0].copy() for a in ARMS})
                if meas is None:
                    raise RuntimeError(f"coop online: stopped by the runtime at t {now + dt:.1f} s")
                for a in ARMS:                              # the next step starts from the measured tips
                    pm, qm = meas[a]
                    pm = np.asarray(pm, float)
                    qn = self.arm[a].ik(pm + self.off[a], np.asarray(qm, float))
                    p[a] = pm
                    q[a] = qn if qn is not None else np.asarray(qm, float)
                    s[a] = self.shaft(a, q[a])
                    nodes[a][-1] = p[a].copy()
        else:
            raise RuntimeError(f"coop: not finished within {max_steps * dt:.0f} s (knife at target point "
                               f"{R['right'].i}/{len(R['right'].wps)} {p['right'].tolist()}, gripper at "
                               f"{R['left'].i}/{len(R['left'].wps)} {p['left'].tolist()})")
        n = len(us["right"])
        t = np.arange(n + 1) * dt
        paths = {a: {"p": np.array(nodes[a]), "u": np.array(us[a]).reshape(-1, 3), "t": t} for a in ARMS}
        for a in ARMS:
            if any(w.jaw is not None for w in R[a].wps):
                paths[a]["jaw"] = np.asarray(jaws[a], float)
            if any(w.roll is not None for w in R[a].wps):
                paths[a]["roll"] = np.asarray(rolls[a], float)
        report = {"events": events, "steps": n, "duration_s": round(n * dt, 1),
                  "left_tool": "nozzle" if self.cfg.arms.left.get("instrument") == "suction" else "gripper",
                  "both_moving_s": round(both_moving * dt, 1), "both_held_s": round(held_steps * dt, 1),
                  "leader_s": {a: round(v * dt, 1) for a, v in leader_steps.items()},
                  "leaders_elected": [e["leader"] for e in events if e["event"] in ("elect", "flip")]}
        if self.edge_log:   # (coop.edge_roll) per cut: from, to, the worst / mean cos(sharp edge, move), the worst
            report["edge"] = [{"arm": a, "cut": i, "from": v[0], "to": v[1], "min_cos": round(v[2], 3),   # in-plane
                               "mean_cos": round(v[3] / max(v[4], 1), 3), "in_plane_min": round(v[5], 3),
                               "roll_deg": round(float(R[a].wps[i].roll), 1)}
                              for (a, i), v in sorted(self.edge_log.items())]
        if self.blk is not None:
            report["block_keepout"] = {"steps_in_solid_silicone": dict(self.blk["inside_steps"])}
            self.log(f"  block_keepout: steps inside the solid silicone: {self.blk['inside_steps']}")
        if self.wax is not None:
            report["wax_solid"] = {"steps_in_uncut_wax": dict(self.wax["inside_steps"])}
            self.log(f"  wax_solid: steps inside the uncut wax: {self.wax['inside_steps']}")
        if self.reach_on:
            report["reach"] = {"from_reach_controller": self.reach_stats[0], "from_safety_only": self.reach_stats[1],
                               "safety_to_go_around": self.reach_stats[2]}
        if self.joint is not None:
            report["joint"] = dict(self.joint.stats, T=self.joint.T,
                                   gap_syntheses=self.joint.gap.syntheses + self.joint.gap1.syntheses,
                                   gap_seconds=round(self.joint.gap.seconds + self.joint.gap1.seconds, 1),
                                   middle_syntheses=self.joint.mid.syntheses,
                                   middle_seconds=round(self.joint.mid.seconds, 1))
            self.log(f"  joint: {report['joint']}")
        if self.rel is not None:
            report["elect_on_conflict"] = bool(getattr(self.c, "elect_on_conflict", False))
            report["relative"] = dict(self.rel_stats, **{k: self.rel.meta.get(k) for k in
                                                          ("gap_min", "eta", "domain_cells", "cells", "backend",
                                                           "pfaces_equals_numpy")})
        return paths, report


def coop_paths(cfg, task, log=print, controllers=None, reverse=False):
    """Plan task (mode coop) collaboratively. reverse: a "back" leg (the same task from its goals to its starts)."""
    from .routes import build_routes
    from .synthesis import load_or_synthesize
    ctrls = controllers or {a: load_or_synthesize(cfg, a, log=log)[0] for a in ARMS}
    if reverse:
        task = copy.deepcopy(task)
        for a in ARMS:
            task[f"start_{a}"], task[f"goal_{a}"] = task[f"goal_{a}"], task[f"start_{a}"]
    errors = []
    for stride in list(Params(cfg, task).field_strides):    # straight-line ranking, then the cost-to-go fields
        t = copy.deepcopy(task)
        t["coop"] = dict(task.get("coop") or {}, field_stride=stride)
        routes, info = build_routes(cfg, t, ctrls)            # (fresh routes: they keep their progress)
        try:
            paths, rep = CoopPlanner(cfg, t, ctrls, routes, log).plan()
        except RuntimeError as e:
            errors.append(f"{'fields' if stride else 'straight-line'} ranking: {e}")
            continue
        rep.update(info, ranking="cost-to-go fields (around the other arm)" if stride else "straight line to the target",
                   **({"first_try": errors[0]} if errors else {}))
        return paths, rep
    raise RuntimeError("coop: no plan; " + " | ".join(errors))

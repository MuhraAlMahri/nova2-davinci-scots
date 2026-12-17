"""
Collaborative two-arm planning (mode: coop) for EVERY task: both arms move at the same time and choose their steps
JOINTLY, as in the Franka project's cooperative game (dual_franka_bridge_latest, mujoco_multi_franka_emergent_game_joint_
obstacles_compliant_rt/dual_franka_mujoco_di3d_rt.py + cooperative_multi_franka_game.py). No arm is a fixed leader,
neither arm is planned around the other as an obstacle, and no arm waits on a script.

Each arm has its own ROUTE (nova2scots/routes.py builds it from the task section): waypoints with a speed, optional
straight-line tracking (cuts), a jaw opening, a dwell (jaws closing / opening), a CONTACT flag (pressing the sponge,
blade in the sponge: this arm makes way only by sliding back along its own straight cut) and an optional SYNC tag
(coop.planar: the whole task at one height). Sync tags are the
task's own order (Franka waypoint pacing / rendezvous): an arm at a tagged waypoint waits there until the other arm has
reached its waypoint with the same tag (e.g. "the gripper holds the sponge before the knife slices"). Nothing else is
ordered: who goes first, who waits and who steps aside is decided step by step below.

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
     coop.leader_weight; the roles last until the leader reaches its waypoint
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
from . import monitors as mon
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


class Waypoint:
    def __init__(self, p, step=2.0, straight=False, jaw=None, dwell=0, sync=None, contact=False):
        self.p = np.round(np.asarray(p, float))
        self.step, self.straight, self.jaw, self.dwell = float(step), bool(straight), jaw, int(dwell)
        self.sync, self.contact = sync, bool(contact)
        self.blade = False                  # coop.blade: was a line segment; now only the blade-plane rule applies
        self.support = False                # coop.support: the gripper's supporting hold (it may give it up, see below)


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
        i, d = self.nearest(pts)
        return self.cost[i] + d + 1e-3 * np.linalg.norm(np.atleast_2d(pts) - self.target, axis=1)


class Route:
    """One arm's progress along its waypoints."""

    def __init__(self, start, wps, jaw0=0.0):
        self.wps = list(wps)
        self.i, self.dwelt, self.reached = 0, 0, set()
        self.seg_from = np.round(np.asarray(start, float))
        self.jaw_prev = self.jaw = float(jaw0)

    @property
    def done(self):
        return self.i >= len(self.wps)

    @property
    def wp(self):
        return None if self.done else self.wps[self.i]

    def target(self, p):
        return p.copy() if self.done else self.wp.p


class CoopPlanner:
    def __init__(self, cfg, task, controllers, routes, log=print):
        """routes: {arm: (start, [Waypoint, ...], jaw at the start)}"""
        self.cfg, self.task, self.log = cfg, task, log
        self.c = Params(cfg, task)
        self.dt = float(cfg.timing.delta)
        self.ctrl = controllers
        self.arm = {a: Arm(cfg, a) for a in ARMS}
        self.off = {a: arm_offset(cfg, a) for a in ARMS}
        self.R = {a: Route(*routes[a]) for a in ARMS}
        self.tip_th = tools.threshold(cfg)                    # 2026-11-30: the instruments' real shapes (tools.py)
        self.shaft_th = float(cfg.monitors.shaft_min_distance)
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
        # (the reach controllers are synthesized by pFaces; without it the moves come from the safety controllers alone,
        # ranked by distance to the target: report Table 6 compares the two)
        from .synthesis import pfaces_available
        self.reach_on = bool(getattr(self.c, "reach", False)) and pfaces_available()
        self.reach_stats = [0, 0]                             # candidate sets taken from the reach controller / not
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
                wg.insert(i, Waypoint(wg[i].p + [0.0, 0.0, self.press_from], wg[i].step))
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
                up = Waypoint(self.exit_point(wk[j - 1].p), wk[j].step)
                up.p[2] = wk[j].p[2]
                wk[j].p = self.exit_point(wk[j - 1].p)
                wk.insert(j + 1, up)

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
        """Waypoints for the gripper from `frm` to `to` AROUND the knife standing at K (T11, user 2026-12-01: "the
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
        routes' next waypoints; every motion is still chosen by the pair search from certified inputs."""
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
            # (pressing = standing at its next support waypoint, also while an earlier waypoint at the same spot is
            # still open: 2026-12-01, the check started ~1 s late and the knife came 4 mm closer than meant)
            js = next((i for i in range(rg.i, len(rg.wps)) if rg.wps[i].support), None)
            if js is None or not np.allclose(p[g], rg.wps[js].p) or remaining < 1.0:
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
            lift = Waypoint(lift_p, self.step_mm)
            if getattr(c, "support_wait", False):
                # T11 (user 2026-12-01): the knife never cuts unsupported. It stops the moment the gripper lets go
                # and goes on only once the gripper presses again, wherever that lets the cut advance (any stretch
                # beyond the let-go rule's own look-ahead, however short; spots ranked to the mm). No such spot: the cut ends.
                needw = min(look + float(getattr(c, "support_gain", 3.0)), remaining)
                # (it keeps pressing for support_settle steps first: on the arms the knife coasts ~1 mm to its stop)
                stay = Waypoint(p[g], self.step_mm, dwell=int(getattr(c, "support_settle", 4)), contact=True)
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
                    # there along its blade (away from the gripper). The gripper's own waypoints stay as they are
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
                    rg.wps[rg.i:rg.i + nrep] = [lift, Waypoint(park, self.step_mm, sync=st["tag"])]    # waits there
                    rg.seg_from, rg.dwelt = p[g].copy(), 0       # (same sync tag) until the gripper is clear, then
                    rk.wp.p = p[k].copy()                        # both go on with their routes (the knife draws back)
                    if self.exit_dir is not None and "back" in st["tags"]:
                        # (the cut back ends inside the sponge: the knife leaves it from here along its blade, then
                        # up, instead of heading for its next waypoint through the sponge)
                        out = Waypoint(self.exit_point(p[k]), self.step_mm, contact=True)
                        out.blade = True
                        up = Waypoint([out.p[0], out.p[1], st["hover"] + 15.0], self.step_mm)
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
                wait = Waypoint(park, self.step_mm, sync=st["tag"])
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
        hold = Waypoint(spot, self.step_mm, contact=True, sync=st["tag"])
        hold.support = True
        later = [Waypoint(spot, self.step_mm, contact=True, sync=t) for t in st["tags"][st["tags"].index(st["tag"]) + 1:]]
        for w in later:                                          # (it supports the strokes still to come from here too)
            w.support = True
        st["cur_via"] = float(st["via"][tuple(spot)][2]) if (way is not None and tuple(spot) in st["via"]) else st["hover"]
        if way is None:
            go, leave = [Waypoint(above, self.step_mm)], [Waypoint(above, self.step_mm)]
        else:
            go = [Waypoint(x, self.step_mm) for x in way[0]]
            if way[1] is None:                                  # (it stays for the next stroke)
                leave = [Waypoint([spot[0], spot[1], st["cur_via"]], self.step_mm)]
            else:
                leave = [Waypoint(x, self.step_mm) for x in way[1]]
                leave[-1].sync = "cleared"                      # parked clear of the knife's whole way back: it waits
                leave.append(Waypoint(way[1][-1], self.step_mm, sync="knife_out"))  # there until the knife is out
        holds = [hold] + later + ([Waypoint(spot, self.step_mm, contact=True, sync="out")] if st["out"] else [])
        press = Waypoint(spot, self.press_step, contact=True, sync=tag)
        if self.press_step < self.step_mm and go[-1].p[2] > spot[2] + self.press_from + 0.5:
            # the slow last stretch starts press_from above the spot ON THE LINE from where it comes in (straight
            # above, or above and to a side for a spot behind the knife: straight above is not clear there)
            e = go[-1].p
            go.append(Waypoint(spot + (e - spot) * self.press_from / (e[2] - spot[2]), self.step_mm))
        if np.linalg.norm(go[-1].p[:2] - spot[:2]) > 0.5:
            press.straight = True                                # (it comes down along that line, not around it)
        rg.wps[rg.i:rg.i + replace] = before + go + [press] + holds + leave
        rg.seg_from, rg.dwelt = p[g].copy(), 0
        wait = Waypoint(p[k], self.step_mm, contact=True, sync=tag)
        wait.blade = True
        rk.wps.insert(rk.i, wait)
        if way is not None and way[1] is not None:               # the knife stays at the end of its cut until then
            j = rk.i + 1 + int(st["out"])                        # the cut's end, or the lift out of it
            end = Waypoint(rk.wps[j].p, self.step_mm, contact=True, sync="cleared")
            end.blade = True
            rk.wps.insert(j + 1, end)
            rk.wps[-1].sync = "knife_out"
        st.update(mode="moving", wait=tag)
        events.append({"t": now, "event": "regrip", "arm": g, "target": [float(v) for v in spot],
                       "how": f"presses again where it stays clear for the next {reach:.0f} mm of the cut; the knife waits"
                              + ("" if way is None else f" (its way there is searched around the knife: {len(way[0])} waypoints)"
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
        tip_ok = tools.gap_pairs(self.cfg, *((F.x, p[o]) if a == "right" else (p[o], F.x))) >= self.tip_th + self.c.tip_buffer + pad
        v = self.shaft_v[a]
        sh = _seg_seg_many(F.x, F.x + v, *s[o]) - 2 * self.r_shaft
        free = tip_ok & (sh >= self.shaft_th + self.c.shaft_buffer + pad)
        if getattr(self.c, "planar", False):                    # one height: the layer of cells at the tip's z
            free &= np.abs(F.x[:, 2] - p[a][2]) <= F.h / 2 + 1e-6
        return free

    def field_value(self, a, p, s, target, pts):
        """Cost-to-go of points pts for arm a toward target around the other arm (re-solved when the target
        changed or the other arm moved more than coop.field_refresh mm)."""
        key = self.field_key[a]
        o = OTHER[a]
        if key is None or not np.allclose(key[0], target) or np.linalg.norm(key[1] - p[o]) > self.c.field_refresh:
            self.fields[a].solve(target, self.free_cells(a, p, s))
            self.field_key[a] = (np.asarray(target, float).copy(), p[o].copy())
        return self.fields[a].value(pts)

    # ------------------------------------------------------------------ geometry (pairs)
    def shaft(self, a, q):
        tip, end = self.arm[a].shaft(q)
        return tip - self.off[a], end - self.off[a]

    def margins(self, p, s):
        """(tip-tip, shafts) margins over the plan check's thresholds + the coop buffers (mm); the shaft margin
        covers shaft-shaft, shaft-pole, shaft-camera and shaft-obstacle (monitors.shafts, at rest)."""
        tip = tools.gap(self.cfg, p["right"], p["left"]) - self.tip_th - self.c.tip_buffer
        sh = mon.shafts(s["right"], s["left"], self.cfg).value - self.shaft_th - self.c.shaft_buffer
        return tip, sh

    def candidates(self, a, p, q, target, wp, hold_only=False, cap=None):
        """[(u, p_next, q_next, shaft_next)] of arm a, best first (hold appended when certified)."""
        safe = self.ctrl[a].safe_inputs(p + self.off[a])
        if not len(safe):
            raise RuntimeError(f"coop: {NAMES[a]} tip {p.tolist()} is outside its certified domain")
        if self.reach_on and not hold_only:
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
            if both is not None and wp is not None and cap is None:     # (a slow waypoint: only moves within its
                both = both & np.all(np.abs(self.ctrl[a].inputs) <= wp.step / self.dt + 1e-9, axis=1)   # speed cap count)
            if both is not None and both.any():
                safe = self.ctrl[a].inputs[both]
                self.reach_stats[0] += 1
            else:
                self.reach_stats[1] += 1
        u_cap = float(cap if cap is not None else (wp.step / self.dt if wp is not None else self.c.u_max))
        safe = safe[np.all(np.abs(safe) <= u_cap + 1e-9, axis=1)
                    & (np.linalg.norm(safe, axis=1) <= float(self.c.speed_3d_max) + 1e-9)]
        du = float(getattr(self.c, "du_max", 0) or 0)            # acceleration limit (per axis per step)
        keep = int(getattr(self.c, "u_dwell", 1) or 1)          # no speeding up / reversing for this many steps
        if self.u_age[a] < keep:
            up = self.u_prev[a]                                 # (slowing down, per axis toward 0, always allowed)
            same = np.all((safe * up >= -1e-9) & (np.abs(safe) <= np.abs(up) + 1e-9), axis=1)
            if same.any() and not hold_only:
                safe = safe[same]
        if hold_only and np.all(np.abs(safe) < 1e-9, axis=1).any():
            du = 0.0        # an arm that has to wait where it stands STOPS (2026-12-01: with the acceleration limit a
                            # knife told to wait at full speed had no certified-smooth stop and rocked +-1.5 mm about
                            # its waiting point, in the sponge); the follower smooths the stop
        if du > 0:
            smooth = np.all(np.abs(safe - self.u_prev[a]) <= du + 1e-9, axis=1)
            if smooth.any():
                safe = safe[smooth]
        zero = np.all(np.abs(safe) < 1e-9, axis=1)
        if hold_only and zero.any():
            safe = safe[zero]
        elif getattr(self.c, "planar", False):                    # the whole task at one height (both arms)
            safe = safe[np.abs(safe[:, 2]) < 1e-9]
        if not len(safe):
            return []
        nxt = p + self.dt * safe
        cost = np.linalg.norm(nxt - target, axis=1) + 1e-3 * np.linalg.norm(safe, axis=1)
        if self.fields is not None and not hold_only and not (wp is not None and wp.straight) \
                and np.linalg.norm(target - p) > 3.0:              # around the other arm (cost-to-go field)
            v = self.field_value(a, self.p_now, self.s_now, target, nxt)
            if np.isfinite(v).any():
                cost = np.where(np.isfinite(v), v, np.inf) + 1e-3 * np.linalg.norm(safe, axis=1)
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
        order = [int(j) for j in np.argsort(cost, kind="stable") if line_ok[j] and np.isfinite(cost[j])]
        picked = order[: int(self.c.candidates)]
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
        return out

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
        back = r.seg_from - p[a]
        n = float(np.linalg.norm(back))
        if n < 1.0:
            return None
        return np.round(p[a] + back * min(1.0, self.c.clear_step / n))

    def rejoin(self, a, p):
        """After making way: continue from the nearest of the upcoming free waypoints (up to and including the next
        one with a contact or a sync: those are never skipped). Returns the number of waypoints skipped."""
        r = self.R[a]
        if r.done:
            return 0
        j = r.i
        while j < len(r.wps) - 1 and not (r.wps[j].contact or r.wps[j].sync):
            j += 1
        best = min(range(r.i, j + 1), key=lambda k: float(np.linalg.norm(r.wps[k].p - p[a])))
        if best > r.i:
            r.seg_from = r.wps[best - 1].p.copy()
            if r.wps[best - 1].jaw is not None:
                r.jaw_prev = r.jaw = float(r.wps[best - 1].jaw)
            skipped, r.i, r.dwelt = best - r.i, best, 0
            return skipped
        return 0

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

    def advance(self, p):
        """Arrive, dwell, rendezvous, advance (twice: a tag reached by one arm releases the other at once)."""
        R = self.R
        for a in ARMS:                                  # finished, then made way: back to its last point
            r = R[a]
            if r.done and r.wps and not np.allclose(p[a], r.wps[-1].p):
                r.i, r.dwelt = len(r.wps) - 1, r.wps[-1].dwell
                r.seg_from = p[a].copy()
        for _ in range(2):
            for a in ARMS:
                r, o = R[a], R[OTHER[a]]
                while not r.done and np.allclose(p[a], r.wp.p):
                    w = r.wp
                    if w.sync:
                        r.reached.add(w.sync)
                    if r.dwelt < w.dwell or (w.sync and w.sync not in o.reached and not o.done):
                        break
                    if w.jaw is not None:
                        r.jaw = float(w.jaw)
                    r.seg_from, r.i, r.dwelt, r.jaw_prev = w.p.copy(), r.i + 1, 0, r.jaw

    # ------------------------------------------------------------------ the game
    def plan(self):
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
        us = {a: [] for a in ARMS}
        roles, clear_t, clear_d, stalled_dirs, still = None, None, None, [], 0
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
            if all(R[a].done for a in ARMS):
                break
            at = {a: (not R[a].done) and bool(np.allclose(p[a], R[a].wp.p)) for a in ARMS}
            waiting = {a: R[a].done or at[a] for a in ARMS}         # dwelling, at a rendezvous, or finished
            contact = {a: (not R[a].done) and R[a].wp.contact for a in ARMS}
            m_tip, m_sh = self.margins(p, s)
            margin = min(m_tip, m_sh)
            if roles is not None and (R[roles[0]].done or at[roles[0]] or R[roles[0]].i != roles[2]):
                events.append({"t": now, "event": "release", "leader": roles[0]})
                if self.slide_back(roles[1], p) is None and self.rejoin(roles[1], p):
                    events.append({"t": now, "event": "rejoin", "arm": roles[1], "at": R[roles[1]].wp.p.tolist()})
                    at = {a: (not R[a].done) and bool(np.allclose(p[a], R[a].wp.p)) for a in ARMS}
                    waiting = {a: R[a].done or at[a] for a in ARMS}
                    contact = {a: (not R[a].done) and R[a].wp.contact for a in ARMS}
                roles, clear_t, stalled_dirs = None, None, []
            route_t = {a: R[a].target(p[a]) for a in ARMS}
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
                if g < 0.0 or (g < trigger and g < margin - 1e-6):
                    return True
                h = int(round(float(getattr(c, "predict_s", 0) or 0) / dt))   # look ahead: elect before moving
                if h and not any(waiting.values()):
                    gp = self.predicted_margin(p, route_t, h)
                    return gp < 0.0 and gp < margin - 1e-6
                return False

            if roles is None and conflict():
                movers = [a for a in ARMS if not waiting[a]]
                if any(contact[a] for a in movers):
                    movers = [a for a in movers if contact[a]]
                if movers:
                    lead = min(movers, key=lambda a: float(np.linalg.norm(p[a] - route_t[a])))
                    if self.can_yield(OTHER[lead], p):              # (else: the pair search alone)
                        roles, clear_t = (lead, OTHER[lead], R[lead].i), None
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
                elif clear_t is None or (np.linalg.norm(p[fol] - clear_t) < 1.5 and margin < c.release):
                    clear_t, clear_d = self.clearance_target(fol, p, lead, route_t[lead], stalled_dirs)
                    events.append({"t": now, "event": "make_way", "arm": fol, "target": clear_t.tolist()})
                if not (margin >= c.release and self.past(p, lead, route_t[lead], fol, route_t[fol])):
                    targets[fol] = clear_t
                    yield_ = fol
            cand = {}
            for a in ARMS:
                if a == yield_ and self.slide_back(a, p) is not None:     # along its own cut line, sponge speed
                    cand[a] = self.candidates(a, p[a], q[a], targets[a], Waypoint(targets[a], self.step_mm, straight=True))
                elif a == yield_:
                    cand[a] = self.candidates(a, p[a], q[a], targets[a], None, cap=c.u_max)
                else:
                    cand[a] = self.candidates(a, p[a], q[a], targets[a], R[a].wp, hold_only=waiting[a])
                if not cand[a]:                                     # no hold certified here: stay close
                    cand[a] = self.candidates(a, p[a], q[a], targets[a], None, cap=10.0)
            pairs = []
            for cr in cand["right"]:
                for cl in cand["left"]:
                    cost = sum(weights[a] * float(np.linalg.norm(x[1] - targets[a])) + c.effort * float(np.linalg.norm(x[0]))
                               for a, x in (("right", cr), ("left", cl)))
                    pairs.append((cost, cr, cl))
            pairs.sort(key=lambda x: x[0])
            chosen, widest = None, None
            for _, cr, cl in pairs[: int(c.pair_tests)]:
                mn = min(self.margins({"right": cr[1], "left": cl[1]}, {"right": cr[3], "left": cl[3]}))
                if mn >= 0.0 or (margin < 0.0 and mn >= margin - 1e-6):
                    chosen = {"right": cr, "left": cl}
                    break
                if widest is None or mn > widest[0]:
                    widest = (mn, cr, cl)
            if chosen is None:                                      # nobody may move safely: both hold
                hold_ok = all(any(np.all(np.abs(x[0]) < 1e-9) for x in cand[a]) for a in ARMS)
                if hold_ok or widest is None:
                    held_steps += 1
                    chosen = {a: (np.zeros(3), p[a].copy(), q[a], s[a]) for a in ARMS}
                else:               # 2026-11-27: a hold is NOT certified here for one arm (edge of its domain): the
                    chosen = {"right": widest[1], "left": widest[2]}    # certified pair that keeps the widest margin
            moving = [a for a in ARMS if np.any(np.abs(chosen[a][0]) > 1e-9)]
            dwelling = any(at[a] and R[a].dwelt < R[a].wp.dwell for a in ARMS)
            still = 0 if (moving or dwelling) else still + 1        # nobody moves (held, or a local minimum)
            if still * dt >= c.flip_after_s:
                still = 0
                if roles is None:
                    movers = [a for a in ARMS if not waiting[a] and self.can_yield(OTHER[a], p)]
                    if not movers:
                        raise RuntimeError(f"coop: stuck at t {now} s with no arm able to make way (both waiting or "
                                           f"in contact; knife at {p['right'].tolist()}, gripper at {p['left'].tolist()})")
                    lead = min(movers, key=lambda a: float(np.linalg.norm(p[a] - route_t[a])))
                    roles = (lead, OTHER[lead], R[lead].i)
                    events.append({"t": now, "event": "elect", "leader": lead, "rule": "stall"})
                elif clear_d is not None and len(stalled_dirs) < 2:
                    stalled_dirs.append(clear_d)
                    events.append({"t": now, "event": "stall: new way out", "arm": roles[1]})
                elif not waiting[roles[1]] and self.can_yield(roles[0], p):   # re-elect after a proven-empty game
                    events.append({"t": now, "event": "flip", "leader": roles[1]})
                    roles, stalled_dirs = (roles[1], roles[0], R[roles[1]].i), []
                else:
                    raise RuntimeError(f"coop: stuck at t {now} s: the {NAMES[roles[0]]} cannot pass and the "
                                       f"{NAMES[roles[1]]} found no way out (knife {p['right'].tolist()}, "
                                       f"gripper {p['left'].tolist()})")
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
                self.u_age[a] = self.u_age[a] + 1 if np.allclose(u, self.u_prev[a]) else 1
                self.u_prev[a] = u.copy()
                if self.blade_n[a] is not None:              # the plane the blade entered the sponge on
                    if not self.in_sponge(pn)[0]:
                        self.anchor[a] = None
                    elif self.anchor[a] is None:
                        self.anchor[a] = p[a].copy()
                p[a], q[a], s[a] = pn, qn, sn
                nodes[a].append(pn.copy())
                jaws[a].append(r.jaw)
        else:
            raise RuntimeError(f"coop: not finished within {max_steps * dt:.0f} s (knife at waypoint "
                               f"{R['right'].i}/{len(R['right'].wps)} {p['right'].tolist()}, gripper at "
                               f"{R['left'].i}/{len(R['left'].wps)} {p['left'].tolist()})")
        n = len(us["right"])
        t = np.arange(n + 1) * dt
        paths = {a: {"p": np.array(nodes[a]), "u": np.array(us[a]).reshape(-1, 3), "t": t} for a in ARMS}
        for a in ARMS:
            if any(w.jaw is not None for w in R[a].wps):
                paths[a]["jaw"] = np.asarray(jaws[a], float)
        report = {"events": events, "steps": n, "duration_s": round(n * dt, 1),
                  "both_moving_s": round(both_moving * dt, 1), "both_held_s": round(held_steps * dt, 1),
                  "leader_s": {a: round(v * dt, 1) for a, v in leader_steps.items()},
                  "leaders_elected": [e["leader"] for e in events if e["event"] in ("elect", "flip")]}
        if self.reach_on:
            report["reach"] = {"from_reach_controller": self.reach_stats[0], "from_safety_only": self.reach_stats[1]}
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

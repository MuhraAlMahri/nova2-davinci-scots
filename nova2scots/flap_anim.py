"""
Task setup scoring (task_setups/scoring, 2026-12-30, user: "i cant see the flap that u lifted in the video"): the
soft flap and the score marks drawn in the video. A scripted picture, not physics: nothing here is simulated and
nothing feeds back into the plan, the safety controllers or the runtime (as rope_anim / tube_anim).

    anim = flap_anim.for_config(cfg, task_name)              # None for other tasks (scoring: the flap; margin_excision:
                                                             # the plug, see PlugAnimation)
    tubes = anim.update(grip_tip, knife_tip, jaw)            # once per video frame, in time order: [(pts, r, rgba)]

The model, per frame:
- The flap lies flat on the pad, hinged along y = grasp.aside's y at the pad's top, its free edge at grasp.point,
  2 x grasp.flap_half_width wide along x. It is drawn as parallel strips from the hinge to the edge.
- While the gripper's jaws are closed and its tip is within 12 mm of where the edge can be (the circle about the
  hinge), the edge follows the tip (turned about the hinge); otherwise the flap keeps its last angle.
- Where the knife's tip has been in the pad (below its top), a dark mark: the score lines.
"""

import numpy as np


class _Marks:
    """Where the knife's tip has been in the block (below its top): the cut marks, drawn on the top."""
    mark_rgba = (0.55, 0.05, 0.05, 1.0)

    def _mark(self, knife_tip):
        k = np.asarray(knife_tip, float)
        if k[2] < self.top:
            if self.cur is None:
                self.cur = [k.copy()]
                self.marks.append(self.cur)
            elif np.linalg.norm(k - self.cur[-1]) > 0.5:
                self.cur.append(k.copy())
        else:
            self.cur = None

    def _mark_tubes(self):
        out = []
        for m in self.marks:
            if len(m) > 1:
                pts = np.array(m)
                pts[:, 2] = self.top + 0.4
                out.append((pts, 0.8, self.mark_rgba))
        return out


def for_config(cfg, task_name):
    """The animation of task_name's soft part (scoring: the flap; margin_excision: the plug), or None."""
    tk = cfg.tasks.get(task_name) or {}
    route = (tk.get("coop") or {}).get("route")
    if route == "scoring":
        return FlapAnimation(cfg, tk)
    if route == "excision":
        return PlugAnimation(cfg, tk)
    return None


def _bezier(a, c, b, n=16):
    s = np.linspace(0.0, 1.0, n)[:, None]
    return (1 - s) ** 2 * a + 2 * (1 - s) * s * c + s ** 2 * b


class FlapAnimation(_Marks):
    """(2026-12-30, user: "make the flap flexible like a silicon layer") each strip a curve from the hinge, lying on
    the pad near it and bending up to the edge: a quadratic Bezier hinge -> (along the pad, 45 % of its length) -> edge."""
    flap_rgba = (0.55, 0.75, 0.95, 1.0)

    def __init__(self, cfg, task):
        g = task.grasp
        self.edge0 = np.asarray(g.point, float)
        aside = np.asarray(g.aside, float)
        self.top = float(cfg.task.rope_box.z[1])
        self.hinge_y = float(aside[1])
        self.L = abs(float(self.edge0[1]) - self.hinge_y)
        self.sign = np.sign(float(self.edge0[1]) - self.hinge_y)
        w = float(g.get("flap_half_width", 18.0))
        self.xs = np.linspace(self.edge0[0] - w, self.edge0[0] + w, int(2 * w // 2.6) + 1)   # touching: a sheet
        self.edge, self.held = self.edge0.copy(), False           # flat
        self.marks, self.cur = [], None
        self.arm = str(g.get("arm", "left"))

    def update(self, grip_tip, knife_tip, jaw):
        g = np.asarray(grip_tip, float)
        gy, gz = float(g[1]) - self.hinge_y, float(g[2]) - self.top
        r = np.hypot(gy * self.sign, gz)
        if jaw < 5.0 and r < self.L + 12.0 and abs(float(g[0]) - self.edge0[0]) < 20.0 and \
                (self.held or np.linalg.norm(g - self.edge0) < 8.0):
            self.held = True                                      # the edge in the jaws: it goes where they go
            self.edge = g.copy()
        elif jaw >= 5.0:
            self.held = False
            if self.edge[2] < self.top + 6.0:                     # let go near the pad: it lies flat again
                self.edge = self.edge0.copy()
        self._mark(knife_tip)
        out = []
        for x in self.xs:
            a = np.array([x, self.hinge_y, self.top + 1.0])
            c = a + np.array([0.0, self.sign * 0.45 * self.L, 0.0])
            b = np.array([x, self.edge[1], max(self.edge[2], self.top + 1.0)])
            out.append((_bezier(a, c, b), 1.6, self.flap_rgba))
        return out + self._mark_tubes()


class PlugAnimation(_Marks):
    """margin_excision: the silicone layer inside the square margin (cut.path) drawn as a slab of touching strips along
    x, on the block's top. With grasp.edge (2026-12-30, user: "it should all be silicon ... the gripper lifts the flap,
    and the knife dissects it horizontally"): once the jaws close on the edge it follows them, bending up from where it
    is still attached to the block (the peel line: the knife's farthest row under it, cut.under); cut under all of it,
    it hangs from the jaws. Without grasp.edge: the old plug, lifted at grasp.point, attached on the last side."""
    plug_rgba = (0.70, 0.72, 0.75, 1.0)
    bed_rgba = (0.62, 0.45, 0.45, 1.0)                            # the cut surface under it

    def __init__(self, cfg, task):
        P = np.array([np.asarray(q, float) for q in task.cut.path])
        self.top = float(cfg.task.rope_box.z[1])
        self.lo, self.hi = P[:, :2].min(0), P[:, :2].max(0)
        self.z_cut = float(P[:, 2].min())                         # the cut's depth: the bed left under the layer
        g = task.grasp
        self.E = np.asarray(g.edge if g.get("edge") is not None else g.point, float)
        self.arm = str(g.get("arm", "left"))
        U = np.array([np.asarray(q, float) for q in (task.cut.get("under") or [])]).reshape(-1, 3)
        self.last = U[-1] if len(U) else P[-1]                    # the cut that frees it
        self.dir = 1.0 if abs(self.E[0] - self.lo[0]) < abs(self.E[0] - self.hi[0]) else -1.0   # the peel goes this way
        self.ys = np.linspace(self.lo[1] + 2.0, self.hi[1] - 2.0, int((self.hi[1] - self.lo[1] - 4.0) // 3.6) + 1)
        self.held, self.free, self.cut_all = False, False, False
        self.hinge = self.lo[0] + 4.0 if self.dir > 0 else self.hi[0] - 4.0   # peel line: attached beyond it
        self.marks, self.cur = [], None

    def _mark(self, knife_tip):                                   # the margin only (not the cut under the layer)
        k = np.asarray(knife_tip, float)
        on_side = min(abs(k[0] - self.lo[0]), abs(k[0] - self.hi[0]), abs(k[1] - self.lo[1]), abs(k[1] - self.hi[1])) < 2.0
        if on_side and not self.held:
            return _Marks._mark(self, knife_tip)
        self.cur = None

    def update(self, grip_tip, knife_tip, jaw):
        g, k = np.asarray(grip_tip, float), np.asarray(knife_tip, float)
        if jaw < 5.0 and (self.held or np.linalg.norm(g[:2] - self.E[:2]) < 6.0):
            self.held = True
        elif jaw >= 5.0:
            self.held = False
        inside = self.lo[0] + 1.0 < k[0] < self.hi[0] - 1.0 and self.lo[1] + 1.0 < k[1] < self.hi[1] - 1.0
        if self.held and k[2] < self.top and inside:              # the knife under the layer: the peel line moves
            self.hinge = max(self.hinge, float(k[0]) + 2.0) if self.dir > 0 else min(self.hinge, float(k[0]) - 2.0)
        if self.held and k[2] < self.top and np.linalg.norm(k[:2] - self.last[:2]) < 2.0:
            self.cut_all = True
        if self.cut_all and k[2] > self.top:
            self.free = True                                      # cut all round and under, the knife out
        self._mark(knife_tip)
        z0, r = self.top - 1.5, 2.6
        L = float(self.hi[0] - self.lo[0])
        far = self.hi[0] if self.dir > 0 else self.lo[0]
        out = []
        for y in self.ys:
            if not self.held or g[2] < self.top + 3.5:            # flat on the block
                pts = np.array([[self.lo[0], y, z0], [self.hi[0], y, z0]])
            elif self.free:                                       # it hangs from the jaws
                a = np.array([g[0], y, g[2] - 1.0 - 0.1 * abs(y - g[1])])
                pts = _bezier(a, a + [0.15 * L * self.dir, 0.0, -0.3 * L], a + [-0.1 * L * self.dir, 0.0, -0.75 * L])
            else:                                                 # attached beyond the peel line, arched up to the jaws
                h = float(np.clip(self.hinge, self.lo[0], self.hi[0]))
                e = np.array([g[0], y, g[2] - 1.0 - 0.12 * abs(y - g[1])])
                a = np.array([h, y, z0])
                bend = _bezier(a, np.array([h, y, e[2]]), e)
                pts = np.vstack([[[far, y, z0]], bend]) if abs(far - h) > 0.5 else bend
            out.append((pts, r, self.plug_rgba))
        if self.held and g[2] >= self.top + 3.5:                  # the bed the knife has cut, where the layer is off
            h = far if self.free else float(np.clip(self.hinge, self.lo[0], self.hi[0]))
            near = self.lo[0] if self.dir > 0 else self.hi[0]
            if abs(h - near) > 1.0:
                for y in self.ys:
                    out.append((np.array([[near, y, self.z_cut + 1.0], [h, y, self.z_cut + 1.0]]), 1.9, self.bed_rgba))
        return out + self._mark_tubes()

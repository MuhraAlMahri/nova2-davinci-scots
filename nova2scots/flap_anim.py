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
    """margin_excision: the plug (the square inside the margin cut.path) drawn as a sheet of strips along x on the
    block's top. Once the gripper (jaws closed, at the plug's edge) lifts, the plug bends up: each strip rises from where
    it is still attached (the last side, until the knife has cut past it) to the jaws and hangs down past them to its
    free end; strips farther (in y) from the jaws rise less. Cut all round, it hangs from the jaws."""
    plug_rgba = (0.7, 0.5, 0.9, 1.0)

    def __init__(self, cfg, task):
        P = np.array([np.asarray(q, float) for q in task.cut.path])
        self.top = float(cfg.task.rope_box.z[1])
        self.lo, self.hi = P[:, :2].min(0), P[:, :2].max(0)
        a, b = P[-2], P[-1]                                       # the last side: attached until it is cut
        self.ax = 0 if abs(a[0] - b[0]) < 1e-6 else 1             # it runs along y (x fixed) or along x
        self.side = a.copy()
        self.G = np.asarray(task.grasp.point, float)
        self.arm = str(task.grasp.get("arm", "left"))
        self.ys = np.linspace(self.lo[1], self.hi[1], int((self.hi[1] - self.lo[1]) // 2.6) + 1)
        self.xs = np.linspace(self.lo[0], self.hi[0], 24)
        self.held = False
        self.freed = set()                                        # strips whose attachment the knife has cut
        self.marks, self.cur = [], None

    def update(self, grip_tip, knife_tip, jaw):
        g, k = np.asarray(grip_tip, float), np.asarray(knife_tip, float)
        if jaw < 5.0 and np.linalg.norm(g[:2] - self.G[:2]) < 15.0:
            self.held = True
        elif jaw >= 5.0:
            self.held = False
        if k[2] < self.top and self.ax == 0 and abs(k[0] - self.side[0]) < 3.0:   # the knife on the last side
            self.freed |= {i for i, y in enumerate(self.ys) if abs(y - k[1]) < 1.5}
        self._mark(knife_tip)
        lift = max(0.0, float(g[2]) - self.G[2]) if self.held else 0.0
        out = []
        for i, y in enumerate(self.ys):
            f = max(0.2, 1.0 - 0.6 * abs(y - g[1]) / max(1e-6, self.hi[1] - self.lo[1]))
            zg = self.top + 1.0 + lift * f                        # this strip's height at the jaws' x
            xg = float(np.clip(g[0], self.lo[0], self.hi[0]))
            free = i in self.freed or len(self.freed) >= len(self.ys) - 1
            z = np.empty(len(self.xs))
            for j, x in enumerate(self.xs):
                if x >= xg:                                       # toward the attached side
                    za = zg if free else self.top + 1.0
                    t = (x - xg) / max(1e-6, self.hi[0] - xg)
                    z[j] = zg + (za - zg) * t
                else:                                             # the free part hangs from the jaws
                    z[j] = max(self.top + 1.0, zg - 0.35 * (xg - x))
            pts = np.c_[self.xs, np.full(len(self.xs), y), z]
            out.append((pts, 1.6, self.plug_rgba))
        return out + self._mark_tubes()

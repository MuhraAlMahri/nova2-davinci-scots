"""
Task setup scoring (task_setups/scoring, 2026-12-30, user: "i cant see the flap that u lifted in the video"): the
soft flap and the score marks drawn in the video. A scripted picture, not physics: nothing here is simulated and
nothing feeds back into the plan, the safety controllers or the runtime (as rope_anim / tube_anim).

    anim = FlapAnimation.for_config(cfg, task_name)          # None for other tasks
    tubes = anim.update(grip_tip, knife_tip, jaw)            # once per video frame, in time order: [(pts, r, rgba)]

The model, per frame:
- The flap lies flat on the pad, hinged along y = grasp.aside's y at the pad's top, its free edge at grasp.point,
  2 x grasp.flap_half_width wide along x. It is drawn as parallel strips from the hinge to the edge.
- While the gripper's jaws are closed and its tip is within 12 mm of where the edge can be (the circle about the
  hinge), the edge follows the tip (turned about the hinge); otherwise the flap keeps its last angle.
- Where the knife's tip has been in the pad (below its top), a dark mark: the score lines.
"""

import numpy as np


class FlapAnimation:
    flap_rgba = (0.55, 0.75, 0.95, 1.0)
    mark_rgba = (0.55, 0.05, 0.05, 1.0)

    @classmethod
    def for_config(cls, cfg, task_name):
        tk = cfg.tasks.get(task_name) or {}
        if (tk.get("coop") or {}).get("route") != "scoring":
            return None
        return cls(cfg, tk)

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
        self.theta = 0.0                                          # flat
        self.marks, self.cur = [], None
        self.arm = str(g.get("arm", "left"))

    def update(self, grip_tip, knife_tip, jaw):
        gy, gz = float(grip_tip[1]) - self.hinge_y, float(grip_tip[2]) - self.top
        r = np.hypot(gy * self.sign, gz)
        if jaw < 5.0 and abs(r - self.L) < 12.0 and abs(float(grip_tip[0]) - self.edge0[0]) < 20.0:
            self.theta = float(np.clip(np.arctan2(gz, gy * self.sign), 0.0, np.pi))
        k = np.asarray(knife_tip, float)
        if k[2] < self.top:                                       # in the pad: a score mark
            if self.cur is None:
                self.cur = [k.copy()]
                self.marks.append(self.cur)
            elif np.linalg.norm(k - self.cur[-1]) > 0.5:
                self.cur.append(k.copy())
        else:
            self.cur = None
        s = np.linspace(0.0, 1.0, 12)[:, None]
        out = []
        for x in self.xs:
            a = np.array([x, self.hinge_y, self.top + 1.0])
            b = a + self.L * np.array([0.0, self.sign * np.cos(self.theta), np.sin(self.theta)])
            out.append((a + s * (b - a), 1.6, self.flap_rgba))
        for m in self.marks:
            if len(m) > 1:
                pts = np.array(m)
                pts[:, 2] = self.top + 0.4                        # drawn on the pad's top
                out.append((pts, 0.8, self.mark_rgba))
        return out

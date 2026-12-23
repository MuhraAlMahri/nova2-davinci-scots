"""
Task setup tube_cut (task_setups/tube_cut): the tube drawn MOVING in the video. A scripted picture, not physics:
nothing here is simulated (no forces, contacts or stiffness) and nothing feeds back into the plan, the safety
controllers or the runtime. The same interface as rope_anim.RopeAnimation (playback.py draws either).

    anim = TubeAnimation(cfg, task)
    pts = anim.update(grip_tip, knife_tip, held)    # once per video frame, in time order: the tube's centre line (mm)

The model, per frame:
- The tube lies on the block's top (geometry.tube_points: from its start, the end the gripper holds, to its far end),
  half sunk into it, and keeps its length.
- Each cut (a pair of cut.targets) runs beside the tube: the stretch of the tube a cut has passed is where the knife's
  tip has been in the block on that cut's line. The tube is free where BOTH cuts have passed.
- While the gripper's tip is down on the tube the tube lies flat (it is held down there). Once the gripper lifts it
  with closed jaws (held, above the tube), the free part from the start hangs from the gripper's tip to where the tube
  is still attached (or to its far end, resting on the block, once it is free all along): straight when taut, sagging
  when slack; its start sticks out past the jaws.
"""

import numpy as np

from . import geometry
from .rope_anim import _hanging


class TubeAnimation:
    color = "tube"

    def __init__(self, cfg, task):
        tb = cfg.task.tube
        self.start, self.far = geometry.tube_points(cfg)
        d = self.far - self.start
        self.L = float(np.linalg.norm(d))
        self.e = d / self.L                                          # along the tube, start -> far end
        self.n = np.array([-self.e[1], self.e[0], 0.0])              # across it, horizontal
        self.radius = float(tb.radius)
        self.top = float(cfg.task.rope_box.z[1])                     # the block's top
        tg = [np.asarray(p, float) for p in task.cut.targets]
        self.lines = [float((tg[i] - self.start) @ self.n) for i in range(0, len(tg), 2)]   # each cut's offset
        self.cut = [None] * len(self.lines)                          # [lo, hi] along the tube each cut has passed
        self.u_hold = float((np.asarray(task.grasp.point, float) - self.start) @ self.e)    # held this far in
        self.lifted_z = self.start[2] + self.radius + 4.0            # the gripper's tip above this: the tube lifted

    def free_to(self):
        """How far from the start the tube is free (both cuts passed, from the start on), 0 if not at the start."""
        if any(c is None for c in self.cut):
            return 0.0
        lo, hi = max(c[0] for c in self.cut), min(c[1] for c in self.cut)
        return float(min(hi, self.L)) if lo <= 1.0 and hi > lo else 0.0

    def update(self, grip_tip, knife_tip, held):
        k = np.asarray(knife_tip, float)
        if k[2] < self.top:
            s, o = float((k - self.start) @ self.e), float((k - self.start) @ self.n)
            if -5.0 <= s <= self.L + 5.0:
                for i, off in enumerate(self.lines):                 # the knife in the block on a cut's line
                    if abs(o - off) < 2.0:
                        c = self.cut[i]
                        self.cut[i] = [s, s] if c is None else [min(c[0], s), max(c[1], s)]
        g = np.asarray(grip_tip, float)
        sa = self.free_to()
        if not held or g[2] < self.lifted_z or sa <= self.u_hold:
            return np.array([self.start, self.far])                  # flat on the block (held down, or not free)
        a = self.start + sa * self.e                                 # attached from here on (the far end if all free)
        hang = _hanging(a, g, max(sa - self.u_hold, float(np.linalg.norm(g - a))))
        up = g - hang[-2] if len(hang) > 1 else np.array([0.0, 0.0, 1.0])
        stub = g + self.u_hold * up / max(np.linalg.norm(up), 1e-9)  # the start, past the jaws
        return np.vstack([self.far[None], hang, stub[None]])

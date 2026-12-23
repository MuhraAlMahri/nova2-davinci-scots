"""
Task setup rope_cut (task_setups/rope_cut): the rope drawn MOVING in the video. A scripted picture, not physics:
nothing here is simulated (no forces, contacts or stiffness) and nothing feeds back into the plan, the safety
controllers or the runtime.

    anim = RopeAnimation(cfg)                       # None-safe: RopeAnimation.for_config(cfg) is None without the task
    pts = anim.update(grip_tip, knife_tip, held)    # once per video frame, in time order: the rope's centre line (mm)

The model, per frame:
- Material: the rope keeps its length L (geometry.rope_points, 167 mm with the rope_cut ends). Material coordinate u
  runs from the knife-side end (0) to the gripper-side end (L).
- Channel: the part of the original rope path inside the silicone block (below its top). While a piece of rope is in
  the channel it can only slide along it.
- Exit: where the rope leaves the channel on the gripper's side. Before the knife has cut over the rope, that is the
  gripper-side hole at the block's top; once it has, it is the furthest point of the run the knife has passed (the cut
  frees the rope behind the knife).
- Held: once the gripper's jaws have closed on it (held), the rope's point 2 mm below the gripper-side end
  (grasp.point vs the end's top) is at the gripper's tip. The free rope runs from the exit to the gripper: straight
  when taut, sagging below the straight line when it has slack. When the gripper needs more free rope than there is,
  the rope slides along the channel (slip s, never back): the knife-side end is drawn down into its hole.
"""

import numpy as np

from . import geometry


def _arc(points):
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    return np.r_[0.0, np.cumsum(seg)]


def _at(points, s_cum, s):
    """Point at arc length s along the polyline (clamped)."""
    s = float(np.clip(s, 0.0, s_cum[-1]))
    i = int(np.clip(np.searchsorted(s_cum, s, side="right") - 1, 0, len(points) - 2))
    t = (s - s_cum[i]) / max(s_cum[i + 1] - s_cum[i], 1e-12)
    return points[i] + t * (points[i + 1] - points[i])


def _piece(points, s_cum, s0, s1, step=2.0):
    """The polyline between arc lengths s0 < s1, sampled every `step` mm and at every corner."""
    if s1 <= s0:
        return np.empty((0, 3))
    ss = np.r_[np.arange(s0, s1, step), [s_ for s_ in s_cum if s0 < s_ < s1], s1]
    return np.array([_at(points, s_cum, s_) for s_ in np.unique(ss)])


def _hanging(a, b, length, n=40):
    """A curve from a to b of about the given length: straight when taut; else a quadratic Bezier whose middle control
    point sags straight down (gravity) until the curve is that long."""
    chord = np.linalg.norm(b - a)
    t = np.linspace(0.0, 1.0, n)[:, None]

    def curve(drop):
        c = (a + b) / 2 - np.array([0.0, 0.0, drop])
        return (1 - t) ** 2 * a + 2 * (1 - t) * t * c + t ** 2 * b
    if length <= chord + 1e-6:
        return curve(0.0)
    lo, hi = 0.0, length
    for _ in range(40):                                  # bisection on the sag
        mid = (lo + hi) / 2
        if _arc(curve(mid))[-1] < length:
            lo = mid
        else:
            hi = mid
    return curve(lo)


class RopeAnimation:
    @staticmethod
    def for_config(cfg, task_name):
        task = cfg.tasks.get(task_name) or {}
        rb = cfg.task.get("rope_box")
        if not rb or not rb.get("solid", False) or not (task.get("grasp") or {}).get("lift_to"):
            return None
        if (task.get("coop") or {}).get("route") == "tube_cut" and cfg.task.get("tube"):
            from .tube_anim import TubeAnimation                    # task_setups/tube_cut: the tube on the top
            return TubeAnimation(cfg, task)
        if not rb.get("rope"):
            return None
        return RopeAnimation(cfg, task)

    def __init__(self, cfg, task):
        rb = cfg.task.rope_box
        self.path = np.array(geometry.rope_points(cfg), float)      # knife-side end top ... gripper-side end top
        self.s = _arc(self.path)
        self.L = float(self.s[-1])
        self.top = float(rb.z[1])                                  # the block's top
        self.radius = float(rb.rope.radius)
        # channel = the path below the block's top: between the two holes
        inside = np.flatnonzero(self.path[:, 2] < self.top - 1e-9)
        self.c0 = float(self.s[inside[0] - 1] + (self.path[inside[0] - 1, 2] - self.top))     # knife-side hole
        self.c1 = float(self.s[inside[-1] + 1] - (self.path[inside[-1] + 1, 2] - self.top))   # gripper-side hole
        run = self.path[2:4]                                        # the horizontal run at mid-height
        self.run_x, self.run_s = (run[0, 0], run[1, 0]), (self.s[2], self.s[3])
        self.u_hold = self.L - float(self.path[-1, 2] - task.grasp.point[2])   # held 2 mm below the end
        self.slip = 0.0
        self.cut_x = None                                           # furthest x the knife has cut to along the run

    def _run_s_at(self, x):
        (x0, x1), (s0, s1) = self.run_x, self.run_s
        return s0 + (float(np.clip(x, min(x0, x1), max(x0, x1))) - x0) / (x1 - x0) * (s1 - s0)

    def update(self, grip_tip, knife_tip, held):
        """The rope's centre line (world mm) for this frame. Call once per frame, in time order."""
        k = np.asarray(knife_tip, float)
        (x0, x1) = self.run_x
        if k[2] < self.top and min(x0, x1) - 2.0 <= k[0] <= max(x0, x1) + 2.0:   # the knife in the block over the run
            self.cut_x = k[0] if self.cut_x is None else min(self.cut_x, k[0])
        if not held:
            return self._shift(self.slip)
        g = np.asarray(grip_tip, float)
        # exit (channel coordinate): the cut point on the run once the knife has passed over it, else the hole
        c_exit = self.c1 if self.cut_x is None else min(self.c1, self._run_s_at(self.cut_x))
        e = _at(self.path, self.s, c_exit)
        need = np.linalg.norm(g - e)
        free = self.u_hold - (c_exit - self.slip)                  # material between the exit and the held point
        if need > free:
            self.slip += need - free                                # pulled along the channel
            free = need
        # knife-side part: material 0..u_exit, sitting at channel coordinates slip..c_exit (the path, shifted)
        stay = _piece(self.path, self.s, self.slip, c_exit)
        hang = _hanging(e, g, free)
        up = g - hang[-2] if len(hang) > 1 else np.array([0.0, 0.0, 1.0])
        stub = g + (self.L - self.u_hold) * up / max(np.linalg.norm(up), 1e-9)   # the end above the jaws
        return np.vstack([stay, hang[1:], stub[None]]) if len(stay) else np.vstack([hang, stub[None]])

    def _shift(self, slip):
        """The rope along its path, slid by `slip` toward the gripper side (nothing held)."""
        return _piece(self.path, self.s, slip, self.L)

    def length(self, pts):
        return float(_arc(np.asarray(pts, float))[-1])

"""
Task setup wax_layers (task_setups/wax_layers): the wax drawn changing in the video. A scripted picture, not physics:
nothing here is simulated (no cutting forces, no suction) and nothing feeds back into the plan, the safety
controllers or the runtime.

    anim = WaxAnimation.for_config(cfg, task_name)      # None without task.wax and the task's layers
    rgba = anim.update(knife_tip, nozzle_tip)           # once per video frame, in time order: one rgba per piece

The wax is drawn as pieces: one per layer (top first, geometry.wax_layers) and strip (in the order cut,
geometry.wax_strips; one strip = the whole layer). anim.geoms are their scene geom names, in the order of rgba.
The model, per frame:
- Cut: the next piece (in the knife's order) is cut once the knife's tip, at its layer's lower face (within 1.5 mm)
  and on its strip's pass line (within 3 mm across), has passed the far rim of the wax (the rim its blade's edge,
  rcm.arms.<knife>.blade, moves toward; without a held blade, the rim away from the knife's start); one piece per pass (the knife
  must have been 3 mm over that face since the last one). From then on it is drawn in the cut colour.
- Cleaned: the next piece not yet clean (cut, or the one being cut: the nozzle may follow the blade) fades out as the nozzle sweeps over it: its opacity drops with the path
  the nozzle's tip has covered at its sweep height (within 2.5 mm) over the piece (inside the rim and its strip, 1 mm
  grace), against the length of the route's sweep for that piece. Fully swept, or half swept and the nozzle lifted
  5 mm away: hidden.
"""

import numpy as np

from . import geometry
from .mjscene import COLORS

ARMS = ("right", "left")


class WaxAnimation:
    @staticmethod
    def for_config(cfg, task_name):
        task = cfg.tasks.get(task_name) or {}
        if not cfg.task.get("wax") or not task.get("layers"):
            return None
        return WaxAnimation(cfg, task)

    def __init__(self, cfg, task):
        from . import routes
        from .instrument import Geometry
        w, lay = cfg.task.wax, task.layers
        (self.cx, self.cy), self.R = (float(v) for v in w.center_xy), float(w.radius)
        self.layers = geometry.wax_layers(cfg)                       # [(z bottom, z top)], top first
        self.strips = geometry.wax_strips(cfg)
        self.knife = str(lay.get("knife", "right"))
        self.vac = next(a for a in ARMS if a != self.knife)
        self.ax = geometry.wax_strip_axis(cfg)                       # the strips' axis; the cut runs along the other
        bl = (((cfg.get("rcm") or {}).get("arms") or {}).get(self.knife) or {}).get("blade")
        if bl is not None:                                           # the way the held blade's edge moves
            z4, x4 = (np.asarray(bl[k], float) for k in ("z4", "x4"))
            self.dir = float(np.sign(-np.cross(z4, x4)[1 - self.ax]))
            tip_sign = float(np.sign(z4[self.ax]))
        else:                                                        # away from the knife's start (along x)
            self.dir = 1.0 if float(task[f"start_{self.knife}"][0]) < self.cx else -1.0
            tip_sign = -1.0
        c = (self.cx, self.cy)
        self.far = c[1 - self.ax] + self.dir * self.R                # the rim the knife has passed once through
        blade = float(Geometry.from_config(cfg, self.knife).e)
        self.pieces = [(i, k) for i in range(len(self.layers)) for k in range(len(self.strips))]   # cut / clean order
        one = len(self.strips) == 1
        self.geoms = [f"wax_layer{i}" if one else f"wax_layer{i}_{k}" for i, k in self.pieces]
        self.ty = [0.5 * (a + b) + tip_sign * 0.5 * blade for a, b in self.strips]   # each strip's pass line (tip)
        self.z_sweep = [z1 + float(lay.get("above_face", 2.0)) for _, z1 in self.layers]
        start = {a: np.asarray(task[f"start_{a}"], float) for a in ARMS}
        r = routes.wax_layers_routes(cfg, task, start)[0][self.vac][1]
        self.sweep_len = []                                          # the route's sweep over each piece (mm)
        for i, k in self.pieces:
            zc = self.z_sweep[i]
            run, total = [], 0.0
            for wp in r + [None]:                                    # consecutive sweep points over this strip
                if wp is not None and abs(float(wp.p[2]) - zc) < 1e-6 and self._over(wp.p, k, 1.0):
                    run.append(wp.p)
                    continue
                if len(run) > 1:
                    total = max(total, float(np.sum(np.linalg.norm(np.diff(run, axis=0), axis=1))))
                run = []
            self.sweep_len.append(max(total, 1.0))
        self.armed = True
        self.cut = [False] * len(self.pieces)
        self.swept = [0.0] * len(self.pieces)
        self.last = None
        self.rgba = {k: np.array([float(v) for v in COLORS[k].split()]) for k in ("wax", "wax_cut")}

    def _over(self, q, k, grace):
        a, b = self.strips[k]
        return bool(np.hypot(q[0] - self.cx, q[1] - self.cy) <= self.R + grace and a - grace <= q[self.ax] <= b + grace)

    @property
    def n_cut(self):
        return sum(self.cut)

    @property
    def n_clean(self):
        return sum(1 for j in range(len(self.pieces)) if self.swept[j] >= self.sweep_len[j])

    def update(self, knife_tip, nozzle_tip):
        k, n = np.asarray(knife_tip, float), np.asarray(nozzle_tip, float)
        j = next((m for m, c in enumerate(self.cut) if not c), None)            # the next piece to cut
        if j is not None:
            i, s = self.pieces[j]
            if k[2] > self.layers[i][0] + 3.0:
                self.armed = True
            if self.armed and abs(k[2] - self.layers[i][0]) < 1.5 and abs(k[self.ax] - self.ty[s]) < 3.0 \
                    and (k[1 - self.ax] - self.far) * self.dir > 0:
                self.cut[j], self.armed = True, False
        j = next((m for m in range(len(self.pieces)) if self.swept[m] < self.sweep_len[m]), None)
        if j is not None and not self.cut[j] and j != next((m for m, c in enumerate(self.cut) if not c), None):
            j = None
        if self.last is not None and j is not None:            # the next piece not yet clean: cut, or being cut (the
                                                               # nozzle following the blade, layers.sweep "trail")
            i, s = self.pieces[j]
            zc = self.z_sweep[i]
            if self._over(n, s, 1.0) and self._over(self.last, s, 1.0) and \
                    max(abs(n[2] - zc), abs(self.last[2] - zc)) < 2.5:
                self.swept[j] = min(self.swept[j] + float(np.linalg.norm(n - self.last)), self.sweep_len[j])
            elif self.swept[j] >= 0.5 * self.sweep_len[j] and n[2] > zc + 5.0:  # swept, and lifted away: gone
                self.swept[j] = self.sweep_len[j]
        self.last = n.copy()
        out = []
        for m in range(len(self.pieces)):
            c = (self.rgba["wax_cut"] if self.cut[m] else self.rgba["wax"]).copy()
            c[3] = 1.0 - self.swept[m] / self.sweep_len[m]
            out.append(c)
        return out

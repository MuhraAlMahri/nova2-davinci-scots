"""
A synthesized safety controller: for each grid cell, the set of certified safe tip velocities.

    ctrl = SafetyController.load("results/controllers/right.npz")
    ctrl.cell(p)            # flat cell index of tip position p (arm base frame, mm), or None
    ctrl.safe_inputs(p)     # (k, 3) array of certified inputs, empty outside the domain

Copied from rob8501_safe_teleop/safe_teleop/controller.py (this group, 2026-11); config_hash covers this
project's config sections.
"""

import hashlib
import json
from pathlib import Path

import numpy as np


class SafetyController:
    def __init__(self, arm, lb, eta, steps, inputs, allowed, meta=None):
        self.arm = arm
        self.lb = np.asarray(lb, np.float64)
        self.eta = np.asarray(eta, np.float64)
        self.steps = np.asarray(steps, int)
        self.inputs = np.asarray(inputs, np.float64)             # (n_u, 3) mm/s
        self.allowed = np.asarray(allowed, bool)                  # (n_x, n_u)
        self.domain = self.allowed.any(axis=1)
        self.meta = meta or {}
        self.ub = self.lb + (self.steps - 1) * self.eta

    @classmethod
    def from_problem(cls, problem, allowed):
        return cls(problem.arm, problem.lb, problem.eta, problem.steps, problem.inputs(), allowed,
                   meta={"delta": problem.delta, "w_max": problem.w_max, "config_hash": config_hash(problem.cfg)})

    def save(self, path, **extra):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        meta = dict(self.meta, **extra)
        np.savez_compressed(path, arm=self.arm, lb=self.lb, eta=self.eta, steps=self.steps, inputs=self.inputs,
                            allowed=np.packbits(self.allowed, axis=1), n_u=self.allowed.shape[1],
                            meta=json.dumps(meta))

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as d:
            allowed = np.unpackbits(d["allowed"], axis=1, count=int(d["n_u"])).astype(bool)
            return cls(str(d["arm"]), d["lb"], d["eta"], d["steps"], d["inputs"], allowed, json.loads(str(d["meta"])))

    def cell(self, p):
        """Flat index (dimension 0 fastest, as in pFaces) of the cell whose centre is nearest p."""
        p = np.asarray(p, float)
        if not np.all(np.isfinite(p)):
            return None                                   # a NaN / inf tip is in no cell: outside the domain
        k = np.floor((p - self.lb) / self.eta + 0.5).astype(int)
        if np.any(k < 0) or np.any(k >= self.steps):
            return None
        return int(k[0] + self.steps[0] * (k[1] + self.steps[1] * k[2]))

    def center(self, flat):
        k = np.array(np.unravel_index(flat, self.steps, order="F"))
        return self.lb + k * self.eta

    def in_domain(self, p):
        c = self.cell(p)
        return c is not None and bool(self.domain[c])

    def safe_inputs(self, p):
        c = self.cell(p)
        if c is None:
            return np.empty((0, 3))
        return self.inputs[self.allowed[c]]


GEOMETRY_VERSION = 5       # 5: obstacles >= obstacle_min_distance, the plate below the depth limit grown up like the load cells (2026-12-20); 4: the load-cell plate as a keep-out (task.platform); 2: load cells padded by the touch depth margin; 3: frame / load cells may be absent (floor depth limit)


def config_hash(cfg):
    """Hash of the config values a controller depends on (resynthesis needed when it changes)."""
    keys = ("instrument", "arms", "robots", "tip_error", "task", "errors", "model", "grid", "speed_zones", "reach")
    blob = {k: cfg[k] for k in keys}
    blob["timing"] = {k: cfg.timing[k] for k in ("delta", "tau")}      # the runtime-only timing values do not matter
    blob["obstacle_min_distance"] = cfg.monitors.get("obstacle_min_distance", 0.0)   # grows the keep-outs (2026-12-20)
    if cfg.get("rcm"):                                               # task setups with a remote centre of motion
        from .rcm import REACH_VERSION
        blob["rcm"] = cfg["rcm"]
        blob["rcm_reach_version"] = REACH_VERSION                    # how the pivoting tool's reach is swept (code)
    if cfg.get("joint_limits"):                                      # joint limits in the spec (jointspec.py)
        from .jointspec import VERSION as JS_VERSION
        blob["joint_limits"], blob["jointspec_version"] = cfg["joint_limits"], JS_VERSION
    blob["geometry_version"] = GEOMETRY_VERSION                      # how the config becomes keep-outs (code)
    blob = json.dumps(blob, sort_keys=True, default=str)
    return hashlib.sha1(blob.encode()).hexdigest()[:16]

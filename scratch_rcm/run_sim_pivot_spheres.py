"""Run scripts/run_sim.py with each rcm pivot point drawn in the video as a red sphere (no repo change).
Usage (from the repo root): python scratch_rcm/run_sim_pivot_spheres.py <run_sim.py arguments...>"""
import runpy
import sys
from pathlib import Path

import numpy as np

ROOT = Path.cwd()
sys.path.insert(0, str(ROOT))
from nova2scots import playback  # noqa: E402

RADIUS_MM = 6.0                        # the shaft is 4 mm in radius: the sphere shows around it
RED = (0.9, 0.05, 0.05, 1.0)
_orig = playback.overlay_geoms


def overlay_geoms(cfg, controllers, traj, k, plan_height, task_name="swap"):
    paths, goals, boxes = _orig(cfg, controllers, traj, k, plan_height, task_name)
    r = cfg.get("rcm") or {}
    if r.get("enabled"):
        goals = list(goals) + [(np.asarray(r.arms[a].port, float), RADIUS_MM, RED) for a in ("right", "left")]
    return paths, goals, boxes


playback.overlay_geoms = overlay_geoms
sys.argv = [str(ROOT / "scripts" / "run_sim.py")] + sys.argv[1:]
runpy.run_path(sys.argv[0], run_name="__main__")

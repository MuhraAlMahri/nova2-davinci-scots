"""Run run_sim_pivot_spheres.py and save the executed joints / wrist angles (traj) to scratch_rcm/traj_<task>.npz."""
import runpy, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from nova2scots import playback
_w = playback.write_video
def write_video(cfg, scene, traj, series, summary, controllers, path, *a, **k):
    np.savez("scratch_rcm/traj_dump.npz", t=series["t"], **{f"q_{x}": traj["q"][x] for x in traj["q"]},
             **{f"theta_{x}": traj["theta"][x] for x in traj["theta"]})
    return _w(cfg, scene, traj, series, summary, controllers, path, *a, **k)
playback.write_video = write_video
sys.argv = ["scratch_rcm/run_sim_pivot_spheres.py"] + sys.argv[1:]
runpy.run_path(sys.argv[0], run_name="__main__")

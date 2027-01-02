"""The online tube_cut_free_end sim with each control tick timed by part (robot state, planner command, monitors and
filter, robot command): which part of a tick goes past the 15 ms deadline. Writes scratch_rcm/turn/tick_prof.npz."""
import runpy
import sys
import time
import numpy as np
sys.path.insert(0, ".")
from nova2scots import runtime
rows = []
orig = runtime.Runtime.tick


def timed(self, now):
    if not getattr(self, "_wrapped", False):
        self._wrapped = True
        for name in ("state", "command"):
            f = getattr(self.robot, name)

            def w(*a, _f=f, _n=name, **k):
                t0 = time.perf_counter()
                try:
                    return _f(*a, **k)
                finally:
                    self._sec[_n] = self._sec.get(_n, 0.0) + time.perf_counter() - t0
            setattr(self.robot, name, w)
        f = self.teleop

        def wt(*a, _f=f, **k):
            t0 = time.perf_counter()
            try:
                return _f(*a, **k)
            finally:
                self._sec["teleop"] = self._sec.get("teleop", 0.0) + time.perf_counter() - t0
        self.teleop = wt
        import nova2scots.monitors as mon
        for name in ("shafts", "tip_separation", "wrist", "rcm_lateral"):
            g = getattr(mon, name)

            def wm(*a, _g=g, _n=name, **k):
                t0 = time.perf_counter()
                try:
                    return _g(*a, **k)
                finally:
                    self._sec["m_" + _n] = self._sec.get("m_" + _n, 0.0) + time.perf_counter() - t0
            setattr(mon, name, wm)
    self._sec = {}
    t0 = time.perf_counter()
    out = orig(self, now)
    rows.append((now, time.perf_counter() - t0, dict(self._sec)))
    return out


runtime.Runtime.tick = timed
sys.argv = ["run_sim.py", "--setup", "scratch_rcm/joint/params_tube_cut_free_end_joint.yaml", "--task",
            "tube_cut_free_end", "--online", "--monitors", "--backend", "numpy", "--no-viewer", "--no-video"]
try:
    runpy.run_path("scripts/run_sim.py", run_name="__main__")
finally:
    keys = sorted({k for r in rows for k in r[2]})
    t = np.array([r[0] for r in rows]); d = np.array([r[1] for r in rows])
    S = {k: np.array([r[2].get(k, 0.0) for r in rows]) for k in keys}
    np.savez("scratch_rcm/turn/tick_prof.npz", t=t, d=d, **S)
    for lo, hi in ((0, 59.7), (59.7, 200)):
        m = (t >= lo) & (t < hi)
        print(f"t {lo}-{hi}: ticks {m.sum()} median {np.median(d[m])*1e3:.2f} ms p99 {np.percentile(d[m], 99)*1e3:.2f} max {d[m].max()*1e3:.2f} over15 {(d[m] > 0.015).sum()}")
        for k in keys:
            print(f"   {k}: median {np.median(S[k][m])*1e3:.2f} p99 {np.percentile(S[k][m], 99)*1e3:.2f} max {S[k][m].max()*1e3:.2f}")
    for i in np.argsort(d)[-12:]:
        print("slow", round(t[i], 2), round(d[i] * 1e3, 2), {k: round(S[k][i] * 1e3, 2) for k in keys})

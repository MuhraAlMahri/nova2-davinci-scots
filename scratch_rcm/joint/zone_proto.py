# prototype: where in d can the real shafts come too close anywhere in the workspace (crop), and per-zone cost
import sys, time, numpy as np
from nova2scots import config, relative, tools
from nova2scots.arm import Arm
from nova2scots.chains import Chains, _seg_seg
setup, task = sys.argv[1], sys.argv[2]
cfg = config.load_setup(setup); cfg.tasks[task]["tool_tip_error"] = 5.5
cfg = config.for_task(cfg, task)
arms = {a: Arm(cfg, a) for a in ("right", "left")}
C = Chains(cfg, arms)
thr = tools.threshold(cfg); print("thr", thr)
ws = cfg.task.workspace
lo = np.array([ws.x[0] - ws.x[1], ws.y[0] - ws.y[1], ws.z[0] - ws.z[1]], float)
steps = relative.grid_steps(lo, -lo, 2.5); e = 2.5
k = np.stack(np.unravel_index(np.arange(np.prod(steps)), tuple(steps), order="F"), 1)
D = lo + k * e
t0 = time.time(); g = C.pair_gap(np.array([[330, 120, 140.]]).repeat(200000, 0), np.array([[330, 120, 140.]]) - D[:200000]); print("200k pair gaps %.2f s" % (time.time() - t0))
W0 = np.array([ws.x[0], ws.y[0], ws.z[0]]); W1 = np.array([ws.x[1], ws.y[1], ws.z[1]])
S = 40.0
lat = np.stack(np.meshgrid(*[np.arange(W0[i] + S / 2, W1[i], S) for i in range(3)], indexing="ij"), -1).reshape(-1, 3)
print("lattice", len(lat))
gmin = np.full(len(D), np.inf); t0 = time.time()
for p in lat:
    for i in range(0, len(D), 500000):
        gmin[i:i + 500000] = np.minimum(gmin[i:i + 500000], C.pair_gap(np.broadcast_to(p, (min(500000, len(D) - i), 3)), p - D[i:i + 500000]))
print("lattice pass %.1f s" % (time.time() - t0))
marg = 1.0 * S * np.sqrt(3) / 2 + e * np.sqrt(3) / 2
cand = gmin < thr + marg
kk = k[cand]; print("cells maybe unsafe somewhere", cand.sum(), "index box", kk.min(0), kk.max(0), "of", steps)
print("cells unsafe at some lattice pt", (gmin < thr).sum())
np.savez("scratch_rcm/joint/zone_gmin_%s.npz" % task, gmin=gmin)

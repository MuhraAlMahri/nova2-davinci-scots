"""Record / compare monitors.shafts and tip_separation on random poses (refactor must not change them)."""
import sys, numpy as np
from nova2scots import config, monitors as mon
from nova2scots.arm import Arm
from nova2scots.coop import arm_offset
out = []
for setup, task in (("task_setups/tube_cut/params_tube_cut.yaml", "tube_cut"),
                    ("task_setups/wax_layers/params_wax_layers.yaml", "wax_layers"),
                    ("task_setups/rcm/params_rcm.yaml", "rcm_probe")):
    cfg = config.for_task(config.load_setup(setup), task)
    arms = {a: Arm(cfg, a) for a in ("right", "left")}
    off = {a: arm_offset(cfg, a) for a in arms}
    rng = np.random.default_rng(0)
    for k in range(150):
        sh, u, tip = {}, {}, {}
        for a in arms:
            q = arms[a].q_start + rng.normal(0, 0.15, len(arms[a].q_start))
            t_, e = arms[a].shaft(q)
            sh[a] = (t_ - off[a], e - off[a]); tip[a] = t_ - off[a]
            u[a] = rng.uniform(-30, 30, 3) * (k % 3 > 0)
        r = mon.shafts(sh["right"], sh["left"], cfg, u["right"], u["left"])
        s = mon.tip_separation(tip["right"], tip["left"], cfg, u["right"], u["left"])
        out.append([r.value, r.threshold, float(r.ok), s.value, s.threshold])
        out.append([hash(r.note) % 1000, 0, 0, hash(s.note) % 1000, 0])
out = np.array(out)
f = "scratch_rcm/self_sufficient/mon_ref.npy"
if sys.argv[1:] == ["save"]:
    np.save(f, out); print("saved", out.shape)
else:
    ref = np.load(f); print("max |diff|:", np.nanmax(np.abs(np.nan_to_num(out) - np.nan_to_num(ref))), "equal:", np.allclose(np.nan_to_num(out), np.nan_to_num(ref)))

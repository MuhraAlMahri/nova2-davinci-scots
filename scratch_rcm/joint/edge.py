import numpy as np, sys
from nova2scots import config, synthesis, coop, relative, tools
setup, task = sys.argv[1], sys.argv[2]
kn, gr, kt = [np.array(eval(x), float) for x in sys.argv[3:6]]
cfg = config.for_task(config.load_setup(setup), task)
c = coop.Params(cfg, cfg.tasks[task])
rel = relative.load_or_synthesize(cfg, tools.threshold(cfg) + float(c.tip_buffer), 2.5)
g = np.arange(-10, 10.01, 2.5); U = np.array([(a, b, cc) for a in g for b in g for cc in g])
Z = np.zeros((1, 3))
for name, pr, pl in (("now", kn, gr), ("target", kt, gr)):
    d = pr - pl
    okR = rel.pairs_ok(d, U, Z)[:, 0]; okL = rel.pairs_ok(d, Z, U)[0]
    print(name, "d", d, "tools gap", round(tools.gap(cfg, pr, pl), 2), "in domain", rel.in_domain(d),
          "knife-only certified", okR.sum(), "max |u| of those", None if not okR.any() else np.abs(U[okR]).max(1).min(),
          "zero ok", bool(rel.pairs_ok(d, Z, Z)[0, 0]))
    if okR.any(): print("   knife moves:", U[okR][np.argsort(np.linalg.norm(U[okR], axis=1))][:8].tolist())

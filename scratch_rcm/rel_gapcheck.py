import sys; from pathlib import Path; sys.path.insert(0, str(Path.cwd()))
import numpy as np
from nova2scots import config, tools
cfg = config.load_setup(sys.argv[1])
rng = np.random.default_rng(0)
P = [(np.array([343.8,121.6,76.]), np.array([347.8,121.6,130.])), (np.array([340.,124,80]), np.array([348.,122,130])),
     (np.array([320.8,121.6,76]), np.array([316.8,121.6,196]))]
for pr, pl in P:
    print(pr, pl, "true %.2f rel %.2f" % (tools.gap(cfg, pr, pl), tools.gap_many(cfg, (pr-pl)[None])[0]))

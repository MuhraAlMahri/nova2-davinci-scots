import sys; from pathlib import Path; sys.path.insert(0, str(Path.cwd()))
import numpy as np
from nova2scots import config, tools
cfg = config.load_setup(sys.argv[1])
P = [([290,140,160],[360,50,120]), ([343.,108,104],[360,50,120]), ([290,140,160],[332,121.6,108]), ([290,140,160],[340,115,104]),
     ([300,108,104],[360,50,120]), ([320,140,140],[340,100,115])]
for pr, pl in P:
    pr, pl = np.array(pr,float), np.array(pl,float)
    print(pr, pl, "true %.2f rel %.2f" % (tools.gap(cfg, pr, pl), tools.gap_many(cfg, (pr-pl)[None])[0]))

import sys; from pathlib import Path; sys.path.insert(0, str(Path.cwd()))
import numpy as np
from nova2scots import config, tools
cfg = config.load_setup("task_setups/wax_layers/params_wax_layers.yaml")
for pr, pl in [([300,97,102],[330,132,108]), ([310,97,102],[352,119,109]), ([300,119,104],[340,102,108]), ([330,119,104],[345,105,108]), ([290,140,160],[360,50,120]), ([345,97,108],[360,50,120])]:
    pr, pl = np.array(pr,float), np.array(pl,float)
    print(pr, pl, "real %.1f rel %.1f" % (tools.gap(cfg, pr, pl), tools.gap_many(cfg, (pr-pl)[None])[0]))

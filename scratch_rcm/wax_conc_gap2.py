import sys; from pathlib import Path; sys.path.insert(0, str(Path.cwd()))
import numpy as np
from nova2scots import config, tools
cfg = config.load_setup("task_setups/wax_layers/params_wax_layers.yaml")
for xk in [300, 315, 330]:
    K = np.array([xk, 108.0, 104.0])
    for y in (114.0, 121.0, 128.0):
        D = next((d for d in np.arange(5, 120, 1.0) if tools.gap(cfg, K, np.array([xk + d, y, 108.0])) >= 29), None)
        D2 = next((d for d in np.arange(5, 120, 1.0) if tools.gap(cfg, K, np.array([xk - d, y, 108.0])) >= 29), None)
        print(f"knife x {xk}, nozzle y {y}: nozzle on the +x side needs >= {D} mm, on the -x side >= {D2} mm")

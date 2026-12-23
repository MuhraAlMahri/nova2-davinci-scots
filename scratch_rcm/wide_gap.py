import sys; from pathlib import Path; sys.path.insert(0, str(Path.cwd()))
import numpy as np
from nova2scots import config, tools
cfg = config.load_setup("task_setups/wax_layers/params_wax_layers.yaml")
cx, cy, R = 332.3, 121.6, 22.0
xs = np.arange(cx - R + 3, cx + R - 2, 3.0)
def phase(name, ty, zk, rows):
    print(name, "nozzle cols x", xs[[0, -1]].tolist(), "step 3; '#' <20  '+' <29  '.' ok  ' ' outside wax")
    for xk in np.arange(cx - R - 6, cx + R + 7, 6.0):
        K = np.array([xk, ty, zk])
        out = []
        for y in rows:
            s = ""
            for x in xs:
                if (x - cx) ** 2 + (y - cy) ** 2 > (R - 2) ** 2: s += " "; continue
                g = tools.gap(cfg, K, np.array([x, y, zk + 4]))
                s += "#" if g < 20 else ("+" if g < 29 else ".")
            out.append(s)
        print(f" knife x {xk:5.1f}: " + " | ".join(out))
phase("A: knife on strip 2 (tip y 119.5), nozzle on strip 1 rows y 104/109/114", 119.5, 104, [104.0, 109.0, 114.0])
phase("B: knife on strip 1 (tip y 97.1), nozzle on strip 2 rows y 129/134/139", 97.1, 102, [129.0, 134.0, 139.0])

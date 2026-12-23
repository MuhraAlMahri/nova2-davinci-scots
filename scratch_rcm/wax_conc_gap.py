import sys; from pathlib import Path; sys.path.insert(0, str(Path.cwd()))
import numpy as np
from nova2scots import config, tools
cfg = config.load_setup("task_setups/wax_layers/params_wax_layers.yaml")
th = tools.threshold(cfg)
xs = np.arange(318, 348, 3.0); ys = [114.0, 119, 124, 129]
for xk in [315, 320, 325, 330, 335, 340, 345, 349]:
    K = np.array([xk, 108.0, 104.0])
    row = []
    for y in ys:
        g = [tools.gap(cfg, K, np.array([x, y, 108.0])) for x in xs]
        row.append("".join("#" if v < th else ("+" if v < th + 9 else ".") for v in g))
    print(f"knife x {xk}:", " | ".join(row))
print("cols x", xs.tolist(), "rows y", ys, "  '#' gap < 20, '+' < 29, '.' ok")

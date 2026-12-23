"""Per nozzle sweep (start -> end of each strip): the largest sideways distance of the plan from the straight line."""
import numpy as np
d = np.load("results/sim/wax_layers/ticks.npz"); t, L = d["t"], d["left_ref"]
xs, starts = (300, 320, 340, 360), {300: 120, 320: 105, 340: 105, 360: 120}
ends = {300: 153, 320: 168, 340: 168, 360: 153}
i = 0
for layer, z in enumerate((108, 106, 104)):
    for x in xs:
        a, b = np.array([x, starts[x], z], float), np.array([x, ends[x], z], float)
        ia = i + np.where(np.linalg.norm(L[i:] - a, axis=1) < 2.5)[0][0]
        ib = ia + np.where(np.linalg.norm(L[ia:] - b, axis=1) < 2.5)[0][0]
        seg = L[ia:ib + 1]
        dev = np.linalg.norm((seg - a)[:, [0, 2]], axis=1).max()
        print(f"layer {layer + 1} strip x {x}: t {t[ia]:6.1f}-{t[ib]:6.1f} s, max off the line {dev:5.1f} mm")
        i = ib

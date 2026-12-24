# gap1 table of the tube's standing knife: won cells for the measured vs the model's standing spot
import sys, numpy as np
from nova2scots import config, synthesis, online, joint
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
D = online.OnlineDriver(cfg, task, ctrls); D.prepare(); G = D.joint.gap1
gl = np.array([294.0, 50.0, 85.0])
for pr in ([286.05, 81.67, 75.64], [286.0, 82.5, 76.0], [286.0, 81.75, 75.75]):
    ds = np.array(pr) - gl; k = G.cell(ds); L = G.levels(ds)
    box = tuple(slice(k[i] - 1, k[i] + 2) for i in range(3))
    print(pr, "cell", k, "target cells certified", int((~G.avoid[box]).sum()), "of 27; won", int((L < joint.INF).sum()), "of", int((~G.avoid).sum()))

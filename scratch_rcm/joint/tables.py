# which reach tables a task builds (grid name, target cell), and how long
import copy, sys, time, collections, numpy as np
from nova2scots import config, synthesis, coop, joint
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t.get("coop") or {}, pairs="joint", field_strides=[0])
built = []; orig = joint.ReachGrid.levels
def lv(self, goal):
    k = self.cell(goal); miss = k not in self.cache; t0 = time.perf_counter(); r = orig(self, goal)
    if miss: built.append((self.name, k, time.perf_counter() - t0))
    return r
joint.ReachGrid.levels = lv
paths, rep = coop.coop_paths(cfg, t, log=lambda *x: None, controllers=ctrls)
c = collections.Counter(n for n, k, s in built); d = {n: len({k for m, k, s in built if m == n}) for n in c}
print(task, "builds", dict(c), "distinct", d, "seconds", {n: round(sum(s for m, k, s in built if m == n), 1) for n in c})

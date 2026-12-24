import copy, sys, time, numpy as np
from nova2scots import config, synthesis, coop, joint
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t.get("coop") or {}, pairs="joint", field_strides=[0])
T = []; orig = joint.JointReach.step
def timed(self, *a, **k):
    t0 = time.perf_counter(); r = orig(self, *a, **k); T.append(time.perf_counter() - t0); return r
joint.JointReach.step = timed
mx = []; om = joint.JointReach.arm_moves
def am(self, *a, **k):
    r = om(self, *a, **k); mx.append(len(r)); return r
joint.JointReach.arm_moves = am
paths, rep = coop.coop_paths(cfg, t, log=lambda *x: None, controllers=ctrls)
T = np.array(T) * 1000
print(task, "steps", len(T), "ms mean %.1f median %.1f p99 %.1f max %.1f" % (T.mean(), np.median(T), np.percentile(T, 99), T.max()), "share>100ms %.2f%%" % (100*(T>100).mean()))
print("moves per arm: median", int(np.median(mx)), "max", max(mx))

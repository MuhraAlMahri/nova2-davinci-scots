import copy, sys, numpy as np
from nova2scots import config, synthesis, coop
setup, task = sys.argv[1], sys.argv[2]
cfg = config.for_task(config.load_setup(setup), task)
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
keep = {}
oi = coop.CoopPlanner.__init__
def init(self, *a, **k): oi(self, *a, **k); keep["P"] = self
coop.CoopPlanner.__init__ = init
t = copy.deepcopy(cfg.tasks[task]); t["coop"] = dict(t.get("coop") or {}, pairs="joint", field_strides=[0], max_s=float(sys.argv[3]), after_where_it_is=True)
try: coop.coop_paths(cfg, t, log=lambda *x: None, controllers=ctrls)
except Exception as e: print("FAIL", str(e)[:200])
for e in keep["P"].events: print(e)

"""Self-clearance (each arm's own links, housing, shaft) along a run's streamed ServoJ commands, with the
self-collision model of the joint-limits branch (.wt/joint-limits/nova2scots/selfcollision.py, read only; the box
along the shaft as that branch's joint_limits.self_housing_z [5.5, 190]). Usage: self_check.py <servoj_commands.txt> [setup]"""
import importlib.util
import re
import sys
import numpy as np
import nova2scots
from nova2scots import config
spec = importlib.util.spec_from_file_location("nova2scots.selfcollision", ".wt/joint-limits/nova2scots/selfcollision.py")
sc = importlib.util.module_from_spec(spec)
sys.modules["nova2scots.selfcollision"] = sc
spec.loader.exec_module(sc)
path = sys.argv[1]
setup = sys.argv[2] if len(sys.argv) > 2 else "scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"
task = sys.argv[3] if len(sys.argv) > 3 else "tube_cut_free_end"
cfg = config.for_task(config.load_setup(setup), task)
cfg.joint_limits = dict(cfg.get("joint_limits") or {}, self_housing_z=[5.5, 190.0])
S = sc.SelfClearance(cfg)
pat = re.compile(r"^(\S+) (right|left) ServoJ\(([^,]+),([^,]+),([^,]+),([^,]+),([^,]+),([^,]+),")
q = {"right": [], "left": []}
for line in open(path):
    m = pat.match(line)
    if m:
        q[m.group(2)].append([float(m.group(i)) for i in range(3, 9)])
for a in ("right", "left"):
    Q = np.array(q[a])[::10]
    best = (99.0, "", -1)
    for i, x in enumerate(Q):
        d, w = S.clearance(a, x)
        if d < best[0]:
            best = (d, w, i)
    print(a, "poses", len(Q), "min self-clearance %.1f mm (%s) at pose %d" % best,
          "J3 range", Q[:, 2].min().round(1), Q[:, 2].max().round(1), "J4 range", Q[:, 3].min().round(1), Q[:, 3].max().round(1))
if len(sys.argv) > 4:                       # the left arm's poses under 10 mm, with their time in the stream
    t = [float(l.split()[0]) for l in open(path) if " left ServoJ(" in l]
    Q = np.array(q["left"]); t = np.array(t); t -= t[0]
    k = np.arange(0, len(Q), 25)
    low = []
    for i in k:
        d, w = S.clearance("left", Q[i])
        if d < 10.0:
            low.append((round(t[i], 1), round(d, 1), w, Q[i].round(1).tolist()))
    print("left stream", round(t[-1], 1), "s; under 10 mm:", len(low))
    for x in low[:3] + low[-3:]:
        print("  ", x)

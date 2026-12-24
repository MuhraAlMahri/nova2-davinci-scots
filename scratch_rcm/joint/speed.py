import copy, time, numpy as np
from nova2scots import config, synthesis, coop, relative, tools, joint
cfg = config.for_task(config.load_setup("task_setups/tube_cut/params_tube_cut.yaml"), "tube_cut")
t = cfg.tasks.tube_cut
c = coop.Params(cfg, t)
rel = relative.load_or_synthesize(cfg, tools.threshold(cfg) + float(c.tip_buffer), 2.5)
t0=time.time(); J = joint.JointReach(cfg, rel); print("init", time.time()-t0)
gl, gr = np.array([294.,148.,85.]), np.array([286.,46.,76.])
L = J.gap.levels(gr-gl); print("gap", J.gap.seconds, "max finite", L[L<joint.INF].max(), "won", (L<joint.INF).sum())
L = J.mid.levels((gr+gl)/2); print("mid", J.mid.seconds, L[L<joint.INF].max(), (L<joint.INF).sum(), L.size)
p={"left":np.array([338.,130.,120.]),"right":np.array([250.,115.,115.])}
U=np.array([[a,b,cc] for a in (-7.5,0,7.5) for b in (-7.5,0,7.5) for cc in (-7.5,0,7.5)])
m,sm,h=J.costs({"left":gl,"right":gr},p,U,U); print("here",h, m.min(), m.max())

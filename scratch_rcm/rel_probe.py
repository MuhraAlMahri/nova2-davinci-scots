import sys, glob, os
from pathlib import Path
sys.path.insert(0, str(Path.cwd()))
import numpy as np
from nova2scots import config, tools, relative
cfg = config.load_setup("task_setups/rope_cut/params_rope_cut.yaml")
f = max(glob.glob("results/cache/controllers/relative_*.npz"), key=os.path.getmtime)
z = np.load(f, allow_pickle=True); meta = z["meta"].item(); print(f, meta)
C = relative.RelativeController(z["lb"], z["eta"], z["steps"], z["ulb"], z["ueta"], z["usteps"], z["bits"], meta)
print("delta", cfg.timing.delta, "w_max", cfg.model.w_max, "tip_th", tools.threshold(cfg))
kn, gr = np.array([340.,124,80]), np.array([348.,122,130])
d = kn - gr
print("d", d, "gap(cfg,r,l)", tools.gap(cfg, kn, gr), "gap_many(d)", tools.gap_many(cfg, d[None])[0])
for dx in [-5,-2.5,0,2.5,5,7.5,10]:
    print(dx, [round(float(tools.gap_many(cfg, (d+[dx,dy,dz])[None])[0]),1) for dy in (-5,0) for dz in (-5,0)])
m = C.allowed_at(d); U = (C.ulb + np.stack(np.unravel_index(np.arange(C.n_u), C.usteps, order="F"),1)*C.ueta)
A = U[m]; print("allowed n", len(A)); print("max vx", A[:,0].max(), "min vy", A[:,1].min())
print(A[(A[:,0]>0)][:20])
S = set(map(tuple, A.astype(int)))
for v in [(10,-10,-10),(10,0,-10),(10,-10,0),(0,-10,-10),(10,0,0),(0,-10,0),(0,0,-10),(20,-10,-30),(10,-10,-30)]:
    print(v, v in S)
print("allowed with |v|<=10 each:", sorted(t for t in S if max(map(abs,t))<=10))
pr = relative.RelativeProblem(cfg, 20.0, 2.5)
print("windows", pr.windows())
k = np.floor((d - C.lb)/C.eta + 0.5).astype(int)
for dz in (-1,0,1):
  for dy in (-1,0,1):
    row=[]
    for dx in range(-1,5):
        kk = k+[dx,dy,dz]; c = int(kk[0]+C.steps[0]*(kk[1]+C.steps[1]*kk[2]))
        row.append(("U" if pr.unsafe[c] else ".")+("D" if np.unpackbits(C.bits[c]).any() else "-"))
    print(dz,dy,row)
print("---- along the straight leg")
tgt = np.array([343.8,121.6,76.0])
for t in np.linspace(0,1,6):
    p = kn+(tgt-kn)*t; dd = p-gr
    print(np.round(p,1), "gap_true %.1f gap_rel %.1f" % (tools.gap(cfg,p,gr), tools.gap_many(cfg,dd[None])[0]), "inDomain", C.in_domain(dd), "unsafe", pr.unsafe[C.cell(dd)])

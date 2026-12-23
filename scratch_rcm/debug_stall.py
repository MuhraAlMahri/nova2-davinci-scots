"""Log candidates / relative verdicts at plan time T0..T1 (s). PYTHONPATH=. python scratch_rcm/debug_stall.py T0 T1"""
import sys
import numpy as np
from pathlib import Path
from nova2scots import config, synthesis, coop, relative
from nova2scots import plan as planning
T0, T1 = float(sys.argv[1]), float(sys.argv[2])
planning.OUT = Path("scratch_rcm/plan_cache_dbg")
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
oc, ook = coop.CoopPlanner.candidates, None
st = {}
def cand(self, a, p, q, target, wp, hold_only=False, cap=None):
    out = oc(self, a, p, q, target, wp, hold_only=hold_only, cap=cap)
    t = len(self.trace) * 0.1
    st["pl"] = self
    if T0 <= t <= T1:
        print(f"t {t:.1f} {a} p {np.round(p,1).tolist()} -> {np.round(target,1).tolist()} hold {hold_only} cap {cap} "
              f"n {len(out)} best {[np.round(x[0],0).tolist() for x in out[:5]]}", flush=True)
        if a == "left" and "right_c" in st:
            d = self.p_now["right"] - p
            ok = self.rel.pairs_ok(d, [x[0] for x in st["right_c"]], [x[0] for x in out])
            from nova2scots import tools
            gaps = [round(float(tools.gap_pairs(self.cfg, cr[1], cl[1])[0]), 1) for cr in st["right_c"][:1] for cl in out[:6]]
            print(f"   rel d {np.round(d,1).tolist()} ok {ok.astype(int).tolist()} real gaps {gaps} in_dom {self.rel.in_domain(d)}", flush=True)
    if a == "right":
        st["right_c"] = out
    return out
coop.CoopPlanner.candidates = cand
RC = relative.RelativeController if hasattr(relative, "RelativeController") else None
ctrls = {a: synthesis.load_or_synthesize(cfg, a, "auto", log=lambda *x: None)[0] for a in ("right", "left")}
_po = None
import nova2scots.relative as R_
for name in dir(R_):
    obj = getattr(R_, name)
    if isinstance(obj, type) and hasattr(obj, "pairs_ok"):
        _po = obj.pairs_ok
        def pairs_ok(self, d, ur, ul, _po=_po):
            ok = _po(self, d, ur, ul)
            pl = st.get("pl")
            t = len(pl.trace) * 0.1 if pl else -1
            if T0 <= t <= T1:
                print(f"   rel d {np.round(d,1).tolist()} ok {int(ok.sum())}/{ok.size}", flush=True)
                if ok.any():
                    i, j = np.argwhere(ok)[0]
                    print("   first ok pair", np.asarray(ur)[i].tolist(), np.asarray(ul)[j].tolist())
            return ok
        obj.pairs_ok = pairs_ok
try:
    planning.load_or_make_plan(cfg, ctrls, "wax_layers", "auto")
except RuntimeError as e:
    print("ERR", e)

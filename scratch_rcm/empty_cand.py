"""When coop.candidates returns [] for an arm, print the sizes after each stage of its filters (once per position)."""
import numpy as np
from pathlib import Path
from nova2scots import config, synthesis, coop
from nova2scots import plan as planning
planning.OUT = Path("scratch_rcm/plan_cache_dbg")
cfg = config.for_task(config.load_setup("task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
cfg.tasks.wax_layers.coop.max_s = 40.0
oc = coop.CoopPlanner.candidates
seen = set()
def cand(self, a, p, q, target, wp, hold_only=False, cap=None):
    out = oc(self, a, p, q, target, wp, hold_only=hold_only, cap=cap)
    key = (a, tuple(np.round(p, 0)), hold_only, cap)
    if not out and key not in seen:
        seen.add(key)
        from nova2scots import synthesis as S
        safe = self.ctrl[a].safe_inputs(p + self.off[a])
        o = coop.OTHER[a]
        peer = self.reach_target.get(o) if hasattr(self, "reach_target") else None
        bits, _ = S.reach_controller(self.cfg, a, np.asarray(target, float) + self.off[a], speed_3d=float(self.c.speed_3d_max),
                                     peer_target_base=np.asarray(peer if peer is not None else self.p_now[o], float) + self.off[o])
        r = None if bits is None else S.reach_inputs(bits, self.ctrl[a], p + self.off[a])
        c_ = self.ctrl[a].cell(p + self.off[a])
        both = None if r is None else (r & self.ctrl[a].allowed[c_])
        print(f"t {len(self.trace)*0.1:.1f} {a} p {p.tolist()} -> {np.round(target,1).tolist()} hold {hold_only} cap {cap} "
              f"step {None if wp is None else wp.step}: safe {len(safe)} zero_in_safe {bool(np.all(np.abs(safe)<1e-9,axis=1).any())} "
              f"reach {None if r is None else int(r.sum())} both {None if both is None else int(both.sum())} "
              f"u_prev {self.u_prev[a].tolist()} u_age {self.u_age[a]}", flush=True)
        if both is not None and both.any():
            ins = self.ctrl[a].inputs[both]
            print("    both inputs:", ins[:12].tolist())
    return out
coop.CoopPlanner.candidates = cand
ctrls = {x: synthesis.load_or_synthesize(cfg, x, "auto", log=lambda *_: None)[0] for x in ("right", "left")}
try:
    planning.load_or_make_plan(cfg, ctrls, "wax_layers", "auto")
except Exception as e:
    print("ERR", str(e)[:300])

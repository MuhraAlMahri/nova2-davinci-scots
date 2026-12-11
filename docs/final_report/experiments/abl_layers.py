"""Ablation of the runtime safety layers under injected command faults (simulated arms, T1 swap)."""
import sys, json, copy, numpy as np
sys.path.insert(0, ".")
from nova2scots import config, synthesis, simrun, runtime, faults as fl, plan as planning
from nova2scots.safety_filter import FilterResult, quantize, filter_command as real_filter
from nova2scots.supervisor import Supervisor, Decision, Mode
cfg = config.for_task(config.load(), "swap")
cfg.sim = {"tau": cfg.timing.tau, "accel": cfg.model.b_decel}      # the worst-case simulated arm of the certificate's model (0.2 s, 100 mm/s^2), as used for the report
ctrls = {a: synthesis.load_or_synthesize(cfg, a, log=lambda *a, **k: None)[0] for a in ("right", "left")}
p = planning.load_or_make_plan(cfg, ctrls, "swap", log=lambda *a, **k: None)
real_update = Supervisor.update
def pass_filter(ctrl, pp, u_nominal, cap=None, hysteresis=None):
    uq = quantize(ctrl, np.asarray(u_nominal, float)); n = len(ctrl.safe_inputs(pp))
    return FilterResult(uq, uq, False, n, n > 0)
def no_update(self, now, results, teleop_seq, in_slow_zone=False, retract_done=False):
    return Decision(Mode.NOMINAL, None)
rows = []
for variant, filt, sup in (("full", True, True), ("no SCOTS filter", False, True), ("no monitors/supervisor", True, False), ("neither", False, False)):
    runtime.filter_command = real_filter if filt else pass_filter
    Supervisor.update = real_update if sup else no_update
    for name in ("none", "unsafe_command", "arms_converge", "stale_feedback", "missed_deadline"):
        f = [] if name == "none" else fl.scenario(cfg, name, simrun.time_scale(cfg, "swap", "sim", p))
        try:
            res = simrun.execute(cfg, p, ctrls, robot="sim", task_name="swap", faults=f, log=lambda *a, **k: None)
            s, series, traj = simrun.evaluate(cfg, p, res, "swap")
            def flat(v):
                return [x for w in v.values() for x in flat(w)] if isinstance(v, dict) else [float(v)]
            ko = min(flat(s["min_keepout_margin_mm"]))
            row = dict(variant=variant, fault=name, tool_gap=s["min_tool_gap_mm"], tip_tip=s["min_tip_tip_mm"], shaft=s["min_shaft_shaft_mm"], keepout=ko,
                       task_time=s["task_time_s"], modified=s.get("filter_modified_fraction"), error=res.error,
                       breach=bool(s["min_tool_gap_mm"] < s["tool_gap_threshold_mm"] or s["min_shaft_shaft_mm"] < s["shaft_threshold_mm"] or ko < 0))
        except Exception as e:
            row = dict(variant=variant, fault=name, error=f"{type(e).__name__}: {str(e)[:120]}")
        rows.append(row); print(row, flush=True)
json.dump(rows, open(sys.argv[1], "w"), indent=1, default=float)

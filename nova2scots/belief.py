"""
Sponge-pose belief and the touch-scan decision (ROB8501 Lecture 17, planning under uncertainty; 2026-11-23).

The sponge's true pose is HIDDEN: the tasks are planned at the config's estimate (task.sponge.center_xy, top_z), and
they only succeed when the real sponge is within the task's tolerance of it (the knife slice inside the black / white
boundary, the gripper pressing ON the sponge). The robot keeps a BELIEF about the estimate's error, a Gaussian per
axis (x, y, top z), and before a cutting task it decides like the lecture's occluded doorway (slides 17-24):

    action  Cut    run the task on the current estimate             reward  0 if aligned, R_fail if not
            Scan   corner touches first (scripts/touch_check.py)    reward  c_scan, then Cut on the corrected estimate

    states  A (aligned: every axis error within the task tolerance)  /  M (misaligned)
    b(A)  = prod_i Pr(|e_i| <= tol_i),  e_i ~ N(0, sigma_i^2)          (the belief over {A, M})

    Q(b, Cut)  = b(A) * 0 + (1 - b(A)) * R_fail
    Q(b, Scan) = c_scan + b'(A) * 0 + (1 - b'(A)) * R_fail             b' = the belief after the touch update
    choose argmax Q;  value of information = Q(Scan) - Q(Cut)

Belief updates (lecture slides 14-15, the Gaussian / Kalman form per axis):
    predict  the sponge was moved by a known d (T4 slide, sigma_move):  mean += d,  sigma^2 += sigma_move^2
             unknown handling / a new session:                          sigma^2 += sigma_drift^2
    correct  a touch measurement m with noise sigma_touch:              K = sigma^2 / (sigma^2 + sigma_touch^2)
             (corner touches with both arms)                            mean += K (m - mean),  sigma^2 *= (1 - K)

The belief is stored in results/sponge_belief.json (mean, sigma, history). It informs the operator; it never
changes what the safety layer allows (L17 slide 25: expected-return optimality is not a safety guarantee).
"""

import json
import math
import time

from . import config

PATH = config.ROOT / "results" / "sponge_belief.json"
AXES = ("x", "y", "z")


def _p_within(tol, sigma):
    """Pr(|e| <= tol) for e ~ N(0, sigma^2)."""
    return 1.0 if sigma <= 0 else math.erf(tol / (sigma * math.sqrt(2.0)))


class SpongeBelief:
    def __init__(self, mean, sigma, history=None):
        self.mean = [float(v) for v in mean]
        self.sigma = [float(v) for v in sigma]
        self.history = list(history or [])

    # ---- storage
    @classmethod
    def load(cls, cfg):
        """The stored belief, or the first one from the config (the 2026-11-20 corner touches)."""
        if PATH.exists():
            d = json.loads(PATH.read_text())
            return cls(d["mean"], d["sigma"], d.get("history"))
        b = cfg.get("belief") or {}
        sp = cfg.task.sponge
        return cls([*sp.center_xy, sp.top_z], b.get("sigma_initial", [2.5, 2.0, 2.0]),
                   [{"t": time.strftime("%Y-%m-%d %H:%M"), "event": "initial", "note": "config estimate"}])

    def save(self):
        PATH.parent.mkdir(parents=True, exist_ok=True)
        PATH.write_text(json.dumps({"mean": [round(v, 2) for v in self.mean], "sigma": [round(v, 3) for v in self.sigma],
                                    "history": self.history[-50:]}, indent=1))

    def _log(self, event, note):
        self.history.append({"t": time.strftime("%Y-%m-%d %H:%M"), "event": event, "note": note,
                             "mean": [round(v, 2) for v in self.mean], "sigma": [round(v, 2) for v in self.sigma]})

    # ---- updates
    def predict(self, d=(0.0, 0.0, 0.0), sigma_add=(0.0, 0.0, 0.0), note=""):
        """Prediction: the sponge moved by a known d (or by nothing known); its uncertainty grows."""
        self.mean = [m + float(dv) for m, dv in zip(self.mean, d)]
        self.sigma = [math.sqrt(s * s + float(a) ** 2) for s, a in zip(self.sigma, sigma_add)]
        self._log("predict", note)
        return self

    def correct(self, measured, sigma_meas, note=""):
        """Correction with a measurement of the pose (per axis; None skips an axis)."""
        for i, (m, sm) in enumerate(zip(measured, sigma_meas)):
            if m is None:
                continue
            s2, r2 = self.sigma[i] ** 2, float(sm) ** 2
            k = s2 / (s2 + r2)
            self.mean[i] += k * (float(m) - self.mean[i])
            self.sigma[i] = math.sqrt((1.0 - k) * s2)
        self._log("correct", note)
        return self

    # ---- the decision
    def p_aligned(self, tol):
        return math.prod(_p_within(t, s) for t, s in zip(tol, self.sigma))

    def decide(self, cfg, task_name):
        """Q(Cut), Q(Scan) and the choice for a task with tasks.<task>.side_cut / cut tolerances (belief.tolerance)."""
        b = cfg.get("belief") or {}
        tol = [float(v) for v in b.get("tolerance", [8.0, 8.0, 2.0])]
        r_fail, c_scan = float(b.get("reward_fail", -10.0)), float(b.get("reward_scan", -1.0))
        sig_t = [float(v) for v in b.get("sigma_touch", [2.5, 2.0, 2.0])]
        p_now = self.p_aligned(tol)
        after = SpongeBelief(self.mean, self.sigma)
        after.correct([0.0] * 3, sig_t)                    # the posterior spread does not depend on the reading
        p_scan = after.p_aligned(tol)
        q_cut = (1.0 - p_now) * r_fail
        q_scan = c_scan + (1.0 - p_scan) * r_fail
        return {"task": task_name, "tolerance_mm": tol, "sigma_mm": [round(s, 2) for s in self.sigma],
                "b_aligned": round(p_now, 3), "b_aligned_after_scan": round(p_scan, 3),
                "Q_cut": round(q_cut, 3), "Q_scan": round(q_scan, 3), "value_of_information": round(q_scan - q_cut, 3),
                "choice": "scan" if q_scan > q_cut else "cut", "reward_fail": r_fail, "reward_scan": c_scan}


def describe(d):
    return (f"L17 scan decision: b(aligned) = {d['b_aligned']:.2f} (sigma x/y/z {d['sigma_mm']} mm vs tolerance "
            f"{d['tolerance_mm']} mm) -> Q(cut now) = {d['Q_cut']:.2f}, Q(scan first) = {d['Q_scan']:.2f} "
            f"(after the touches b = {d['b_aligned_after_scan']:.2f}): "
            + ("SCAN FIRST - run scripts/touch_check.py --corners with both arms" if d["choice"] == "scan"
               else "CUT NOW - the scan would not pay for itself"))

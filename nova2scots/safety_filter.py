"""
(Copied from rob8501_safe_teleop/safe_teleop/safety_filter.py, this group, 2026-11; 2027-01-01: smooth.)

Minimal-intervention safety filter: send the certified safe input closest to the operator's command.

    result = filter_command(ctrl, p_tip, u_N)            # result.u is None -> no safe input: backup
    result = filter_command(ctrl, p_tip, u_N, cap=10.0)  # DEGRADED: only safe inputs with |u|_inf <= cap

"Modified" means the filter chose something other than the plain quantization of u_N to the input
grid (quantization alone is not an intervention).

Boundary hysteresis (anti-chatter). At a boundary the nearest certified input can alternate: a cell
allows moving toward the limit, the next cell only allows moving back (seen at the depth limit as
-10/+10 mm/s every ~0.3 s). Once the filter has pushed the tip back against the operator along an
axis, it prefers certified inputs that do not push into that boundary again, until the operator stops
pushing that way or the tip has moved `release_distance` away. Only certified inputs are ever chosen:
if the preferred subset is empty the full certified set is used, so the guarantee is unchanged.
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class FilterResult:
    u: np.ndarray | None      # mm/s, the input to apply for one sampling period (None = no safe input)
    u_quantized: np.ndarray   # u_N rounded to the input grid (what an unfiltered system would send)
    modified: bool            # the filter intervened
    n_safe: int               # certified safe inputs at this cell (after the cap)
    in_domain: bool


def quantize(ctrl, u):
    lo, hi = ctrl.inputs.min(axis=0), ctrl.inputs.max(axis=0)
    step = ctrl.inputs[1, 0] - ctrl.inputs[0, 0] if len(ctrl.inputs) > 1 else 1.0
    return np.clip(np.round((np.asarray(u, float) - lo) / step) * step + lo, lo, hi)


class BoundaryHysteresis:
    def __init__(self, release_distance=10.0, deadband=1.0):
        self.release_distance, self.deadband = release_distance, deadband
        self.blocked = {}          # axis -> (sign the operator pushes, tip coordinate when blocked)

    def reset(self):
        self.blocked.clear()

    def restrict(self, safe, p):
        for axis, (sign, at) in list(self.blocked.items()):
            if sign * (p[axis] - at) < -self.release_distance:          # moved away from the boundary
                del self.blocked[axis]
        keep = np.ones(len(safe), bool)
        for axis, (sign, _) in self.blocked.items():
            keep &= sign * safe[:, axis] <= 0.0
        return safe[keep] if keep.any() else safe

    def update(self, u_nominal, u, p):
        for axis in range(3):
            push = u_nominal[axis]
            sign = 0.0 if abs(push) <= self.deadband else np.sign(push)
            if axis in self.blocked and sign != self.blocked[axis][0]:
                del self.blocked[axis]                                  # the operator stopped pushing
            if sign != 0.0 and u[axis] * sign < 0.0:
                self.blocked[axis] = (sign, float(p[axis]))             # pushed back against the operator


def filter_command(ctrl, p, u_nominal, cap=None, hysteresis=None, norm_cap=None, smooth=None):
    """norm_cap (2026-12-20): only certified inputs whose 3D speed is <= norm_cap (the robot I/O's tip-speed cap), so
    the I/O never has to slow a certified input down (slowing a diagonal input changes its direction).
    smooth (2027-01-01, the 20 ms joint acceleration): (u_last, du): where the nominal input is not certified, the
    certified inputs within du per axis of the last streamed velocity first (as the hysteresis: only certified inputs,
    the full set when none is that close)."""
    u_nominal = np.asarray(u_nominal, float)
    uq = quantize(ctrl, u_nominal)
    safe = ctrl.safe_inputs(p)
    in_domain = len(safe) > 0
    if cap is not None and len(safe):
        safe = safe[np.max(np.abs(safe), axis=1) <= cap + 1e-9]
    if norm_cap is not None and len(safe):
        safe = safe[np.linalg.norm(safe, axis=1) <= norm_cap + 1e-9]
    if not len(safe):
        return FilterResult(None, uq, True, 0, in_domain)
    n_safe = len(safe)
    if hysteresis is not None:
        safe = hysteresis.restrict(safe, np.asarray(p, float))
    if smooth is not None and smooth[0] is not None and not np.any(np.all(np.abs(safe - uq) < 1e-9, axis=1)):
        # (only where the nominal input is not certified: a certified one is taken as it is, e.g. the two-arm plan's
        # move, whose pair the relative controller certified)
        near = np.all(np.abs(safe - np.asarray(smooth[0], float)) <= float(smooth[1]) + 1e-9, axis=1)
        if near.any():
            safe = safe[near]
    # nearest in the Euclidean norm; ties -> the slower input (then the first, deterministic)
    cost = np.linalg.norm(safe - u_nominal, axis=1) + 1e-9 * np.linalg.norm(safe, axis=1)
    u = safe[int(np.argmin(cost))]
    if hysteresis is not None:
        hysteresis.update(u_nominal, u, np.asarray(p, float))
    return FilterResult(u, uq, bool(np.any(np.abs(u - uq) > 1e-9)), n_safe, in_domain)

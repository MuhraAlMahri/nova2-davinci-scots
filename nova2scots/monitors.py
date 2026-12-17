"""
Runtime monitors. Each is an independent function returning a MonitorResult with the measured
value, its threshold and the response the supervisor must take when it fails.

    1 force          contact force > F_max                          -> BACKUP
    2 domain         predicted tip outside the controller domain    -> BACKUP
    3 tip_separation ||p1 - p2|| < R_sep + eps1 + eps2 + 2 w_max tau + c^2/(2b)  -> HOLD
    4 shafts         shaft-shaft / shaft-pole surface distance      -> HOLD   (not in the certificate)
                     (3, 4: on delay-predicted positions, which covers c*tau; 2 w_max tau = the two
                     tips' prediction error; c = closing speed of the commands; c^2/(2b) = braking)
    5 freshness      teleop command age, control-loop deadline      -> HOLD
    6 residual       measured vs predicted tip motion               -> DEGRADED
    7 camera         frame age -> DEGRADED;  sponge drift           -> BACKUP + resynthesis
    8 wrist          measured wrist pitch / yaw away from straight while commanded straight (task a)
                     -> DEGRADED (tracking error of the instrument)
    9 feedback       age of the arm's state feedback (port 30004) > feedback_max_age -> HOLD
   10 schedule       tip vs its point on the two-arm plan (plan clock) > schedule_max_dev -> DEGRADED
                     (the shared plan clock also slows / stops, so the other arm waits)
   11 robot_status   live arms (nova2scots/live.py): feedback mode not 5/7, error flag or not enabled -> HOLD
   12 wrist_age      live instruments: wrist read-back older than timing.wrist_max_age -> HOLD
   13 progress       (simrun) no plan-clock progress for monitors.stuck_max_s, task unfinished -> BACKUP, then the task
                     ends with both arms retracted and holding (ROB8501 L16 slide 38)
   14 rcm_lateral    (task_setups/rcm) the shaft's sideways offset at the pivot, measured from the joints and predicted
                     over the delay, outside the lateral controller's certified domain or beyond rcm.lateral_max
                     -> HOLD (the arm stops; nothing moves the shaft sideways any further)

Copied from rob8501_safe_teleop/safe_teleop/monitors.py (this group, 2026-11); adapted: per-arm tip errors, shaft radius from the instrument config, the camera body as a shaft obstacle, the wrist-straight monitor (8), feedback age (9) and schedule
deviation (10) for two-arm plans (Block 4).
"""

from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from .clearance import segment_box, segment_closest
from .config import tip_error
from .geometry import camera_box, obstacles, platform_boxes


class Response(IntEnum):          # ordered: a larger value wins
    NONE = 0
    DEGRADED = 1
    HOLD = 2
    BACKUP = 3


@dataclass
class MonitorResult:
    name: str
    ok: bool
    value: float
    threshold: float
    response: Response            # what to do when not ok (NONE when ok)
    note: str = ""


def _result(name, bad, value, threshold, response, note=""):
    """Write `bad` so that a NaN value is bad (e.g. `not d >= thr`): NaN comparisons are False."""
    return MonitorResult(name, not bad, float(value), float(threshold), response if bad else Response.NONE, note)


def force(f_newton, cfg):
    """1. Contact force from the frame load cells (None = no sensor: reported, never trips)."""
    if f_newton is None:
        return MonitorResult("force", True, float("nan"), cfg.monitors.force_max, Response.NONE, "no sensor")
    return _result("force", f_newton > cfg.monitors.force_max, f_newton, cfg.monitors.force_max, Response.BACKUP)


def domain(ctrl, p_hat):
    """2. The (delay-predicted) tip must be in a cell of the controller domain."""
    inside = ctrl.in_domain(p_hat)
    return _result("domain", not inside, 0.0 if inside else 1.0, 0.5, Response.BACKUP,
                   "" if inside else f"p={np.round(p_hat, 1).tolist()}")


def braking(closing_speed, cfg):
    """Distance (mm) covered while braking from `closing_speed` at the measured deceleration b."""
    c = max(0.0, float(closing_speed))
    return c * c / (2.0 * cfg.model.b_decel)


def prediction_margin(cfg):
    """Both tips may deviate from their delay-predicted positions by up to w_max * tau (model p_dot = u + w)."""
    return 2.0 * cfg.model.w_max * cfg.timing.tau


def closing_speed(a, b, u_a, u_b):
    """Speed (mm/s) at which points a and b approach each other under velocities u_a, u_b (0 if apart)."""
    d = np.asarray(a, float) - np.asarray(b, float)
    n = np.linalg.norm(d)
    if n < 1e-9:
        return 0.0
    return max(0.0, -float(d @ (np.asarray(u_a, float) - np.asarray(u_b, float))) / n)


def tip_separation(p_right_world, p_left_world, cfg, u_right=None, u_left=None):
    """3. Tip-to-tip distance (world frame). Pass the delay-predicted tips and the current commands:
    the threshold grows by the braking distance at the closing speed (stopping budget)."""
    eps = tip_error(cfg, "right") + tip_error(cfg, "left")
    zero = np.zeros(3)
    c = closing_speed(p_right_world, p_left_world, zero if u_right is None else u_right,
                      zero if u_left is None else u_left)
    from . import tools                     # 2026-11-30: the instruments' real shapes, surface to surface
    threshold = tools.threshold(cfg) + prediction_margin(cfg) + braking(c, cfg)
    d = tools.gap(cfg, p_right_world, p_left_world)
    return _result("tip_separation", not d >= threshold, d, threshold, Response.HOLD,      # (NaN fails)
                   f"closing {c:.0f} mm/s" if c > 0 else "")


def shafts(shaft_right, shaft_left, cfg, u_right=None, u_left=None, housing_R=None):
    """4. Surface distance between the two shafts and from each shaft to the camera pole and camera (world).
    The tool orientation is held, so a shaft translates with its tip velocity; the threshold of each
    pair grows by the braking distance at that pair's closing speed.
    2026-12-12: the instrument HOUSINGS too (nova2scots/housing.py): each housing box to the pole, the camera, the
    plate, the obstacles, the other shaft and the other housing, with the same limit. housing_R = {arm: world
    rotation of frame {1}} when the tool orientation is not the task's held one (default: the held orientation)."""
    m, t = cfg.monitors, cfg.task.camera_pole
    r = cfg.instrument.shaft_radius
    cam = camera_box(cfg)
    plat = platform_boxes(cfg)
    zero = np.zeros(3)
    ur = zero if u_right is None else np.asarray(u_right, float)
    ul = zero if u_left is None else np.asarray(u_left, float)
    pole = (np.array([*t.center_xy, t.z[0]]), np.array([*t.center_xy, t.z[1]]))
    d, c1, c2 = segment_closest(*shaft_right, *shaft_left)
    cases = [("shaft-shaft", d - 2 * r, braking(closing_speed(c1, c2, ur, ul), cfg))]
    for name, shaft, u in (("right shaft-pole", shaft_right, ur), ("left shaft-pole", shaft_left, ul)):
        d, c1, c2 = segment_closest(*shaft, *pole)
        cases.append((name, d - r - t.radius, braking(closing_speed(c1, c2, u, zero), cfg)))
        side = name.split()[0]
        cases.append((f"{side} shaft-camera", segment_box(*shaft, cam) - r, braking(float(np.max(np.abs(u))), cfg)))
        for b in plat:                                            # 2026-11-25: the load-cell plate behind the sponge
            cases.append((f"{side} shaft-{b.name}", segment_box(*shaft, b) - r, braking(float(np.max(np.abs(u))), cfg)))
        for o in obstacles(cfg):                                  # T9: upright rods (the pencil)
            d, c1, c2 = segment_closest(*shaft, *o["seg"])
            cases.append((f"{side} shaft-{o['name']}", d - r - o["radius"], braking(closing_speed(c1, c2, u, zero), cfg)))
    from . import housing
    for name, d in housing.distances(cfg, {"right": shaft_right, "left": shaft_left}, housing_R):
        u_rel = (float(np.max(np.abs(ur))) + float(np.max(np.abs(ul)))) if ("shaft" in name.split("-")[1] or name == "housing-housing") \
            else float(np.max(np.abs(ur if name.startswith("right") else ul)))
        cases.append((name, d, braking(u_rel, cfg)))
    which, d, extra = min(cases, key=lambda c: c[1] - c[2])
    threshold = m.shaft_min_distance + prediction_margin(cfg) + extra
    return _result("shafts", not d >= threshold, d, threshold, Response.HOLD,
                   which if "housing" in which else (which.split()[-1] if " " in which else which))


def freshness(now, teleop_stamp, tick_duration, cfg):
    """5. Operator command age and the control loop deadline."""
    age = now - teleop_stamp if teleop_stamp is not None else np.inf
    if age > cfg.timing.teleop_max_age:
        return _result("freshness", True, age, cfg.timing.teleop_max_age, Response.HOLD, "teleop command stale")
    if tick_duration > cfg.timing.loop_deadline:
        return _result("freshness", True, tick_duration, cfg.timing.loop_deadline, Response.HOLD, "deadline missed")
    return _result("freshness", False, age, cfg.timing.teleop_max_age, Response.HOLD)


def residual(p_meas, p_pred, cfg):
    """6. Tracking residual: measured tip vs the tip predicted from the commands (model p_dot = u + w)."""
    e = float(np.linalg.norm(np.asarray(p_meas) - np.asarray(p_pred)))
    return _result("residual", not e <= cfg.monitors.residual_max, e, cfg.monitors.residual_max, Response.DEGRADED)


def camera(now, frame_stamp, sponge_now, sponge_synth, cfg):
    """7. Camera freshness (-> DEGRADED) and sponge drift from the synthesis-time estimate (-> BACKUP).

    sponge_* = (center_x, center_y, top_z) in the world frame, or None when not available."""
    if sponge_now is not None and sponge_synth is not None:
        drift = float(np.max(np.abs(np.asarray(sponge_now) - np.asarray(sponge_synth))))
        if drift > cfg.monitors.sponge_drift_max:
            return _result("camera", True, drift, cfg.monitors.sponge_drift_max, Response.BACKUP,
                           "sponge moved: resynthesis required")
    age = now - frame_stamp if frame_stamp is not None else np.inf
    return _result("camera", age > cfg.timing.camera_max_age, age, cfg.timing.camera_max_age, Response.DEGRADED,
                   "camera stale" if age > cfg.timing.camera_max_age else "")


def wrist(theta_rad, cfg, commanded=(0.0, 0.0, 0.0)):
    """8. Measured wrist pitch / yaw (instrument_state.py) vs the commanded wrist (straight in task a)."""
    err = float(np.degrees(np.max(np.abs(np.asarray(theta_rad, float)[1:] - np.asarray(commanded, float)[1:]))))
    lim = cfg.monitors.wrist_straight_max_deg
    bad = not err <= lim                                              # NaN (no valid read-back) fails
    return _result("wrist", bad, err, lim, Response.DEGRADED, "wrist not straight" if bad else "")


def feedback(age_s, cfg):
    """9. Robot state feedback age: a frozen feedback stream means the measured tip is no longer the tip."""
    lim = cfg.timing.feedback_max_age
    return _result("feedback", not age_s <= lim, age_s, lim, Response.HOLD, "feedback stale" if not age_s <= lim else "")


def schedule(p_meas, p_ref, cfg):
    """10. Deviation from the arm's point on the two-arm plan at the current plan-clock time (base frame, mm).
    The plan's space-time separation assumes both arms are on schedule; the shared plan clock slows down
    from this deviation and stops at tasks.<task>.execute.schedule_pause_dev, so a lagging arm is waited for."""
    e = float(np.linalg.norm(np.asarray(p_meas, float) - np.asarray(p_ref, float)))
    lim = cfg.monitors.schedule_max_dev
    bad = not e <= lim
    return _result("schedule", bad, e, lim, Response.DEGRADED, "behind / off the plan" if bad else "")


def rcm_lateral(l_hat, cfg, lateral=None, domain=None):
    """14. Shaft offset at the pivot (mm, 2D, delay-predicted). Fails when |l| exceeds the limit or (given the lateral
    controller and its domain) l is in no certified cell."""
    lim = float(cfg.rcm.lateral_max) - float(cfg.rcm.get("allowance", 0.0))
    n = float(np.linalg.norm(l_hat))
    certified = True
    if lateral is not None and domain is not None:
        c = lateral.cell(l_hat)
        certified = c is not None and bool(domain[c])
    bad = not (n <= lim and certified)
    return _result("rcm_lateral", bad, n, lim, Response.HOLD,
                   ("" if not bad else ("beyond the limit" if not n <= lim else "outside the certified offsets")))


class Predictor:
    """Delay compensation: p_hat = p_meas + motion of the commands still in flight (last tau seconds).
    Also gives the one-step prediction for the residual monitor."""

    def __init__(self, tau):
        self.tau = tau
        self.history = []                 # (t_sent, u, duration)

    def record(self, t, u, duration):
        self.history.append((t, np.asarray(u, float), duration))
        cutoff = t - self.tau - 1.0
        while self.history and self.history[0][0] < cutoff:
            self.history.pop(0)

    def in_flight(self, now):
        """Displacement commanded in (now - tau, now] that the robot has not executed yet."""
        out = np.zeros(3)
        for t, u, duration in self.history:
            overlap = min(now, t + duration) - max(now - self.tau, t)
            if overlap > 0:
                out += u * overlap
        return out

    def predict(self, p_meas, now):
        return np.asarray(p_meas, float) + self.in_flight(now)

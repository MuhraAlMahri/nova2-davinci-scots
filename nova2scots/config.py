"""
Load config/params.yaml and derive the safety quantities.

    cfg = load()                  # dict with attribute access: cfg.timing.delta == cfg["timing"]["delta"]
    tip_error(cfg, "right")       # mm, CAD or verified allowance for that arm
    derived(cfg, "right")         # inflation terms and zone sizes for that arm (mm)
    tbd_entries()                 # [(line number, key path, line)] of every "# TBD" value

derived() is adapted from rob8501_safe_teleop/safe_teleop/config.py (this group, 2026-11): the single
errors.tip_calibration there is replaced by the per-arm tip_error allowance.
"""

import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
CONFIG_PATH = ROOT / "config" / "params.yaml"


class Node(dict):
    """dict with attribute access, recursively."""

    def __getattr__(self, key):
        try:
            return self[key]
        except KeyError as error:
            raise AttributeError(key) from error

    __setattr__ = dict.__setitem__


def _wrap(value):
    if isinstance(value, dict):
        return Node({k: _wrap(v) for k, v in value.items()})
    if isinstance(value, list):
        return [_wrap(v) for v in value]
    return value


def load(path=CONFIG_PATH):
    with open(path, encoding="utf-8") as stream:
        return _wrap(yaml.safe_load(stream))


def merge(base, overlay):
    """base with overlay's values put in, recursively (dicts merge, everything else is replaced)."""
    out = dict(base)
    for k, v in (overlay or {}).items():
        out[k] = merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def _setup_layers(path, seen=()):
    """The overlay at path, after the setups it includes (`include: [paths relative to this file]`), in order."""
    path = Path(path).resolve()
    if path in seen:
        raise ValueError(f"task setup includes itself: {path}")
    with open(path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    out = []
    for inc in data.pop("include", None) or []:
        out += _setup_layers(path.parent / inc, seen + (path,))
    return out + [data]


def load_setup(overlay_path, base_path=CONFIG_PATH):
    """A task setup (task_setups/<name>/*.yaml): config/params.yaml with the setup's values put in. A setup may build
    on others with `include: [../rcm/params_rcm.yaml, ...]` (relative to its own file): those are put in first, in
    order, then the setup's own values."""
    with open(base_path, encoding="utf-8") as a:
        cfg = yaml.safe_load(a)
    for layer in _setup_layers(overlay_path):
        cfg = merge(cfg, layer)
    return _wrap(cfg)


def for_task(cfg, task_name):
    """The config for running `task_name`: a task with a `wrist` section (T8 side cut) holds each instrument wrist at
    those (roll, pitch, yaw) deg for the whole task (arms.<arm>.held_wrist_deg: the arm model, the safety controllers,
    the plan and the wrist monitor all use it). A task with `obstacles` (T9) adds them to task.obstacles (keep-outs for the
    controllers, the plan and the shaft monitor). Other tasks: unchanged."""
    import copy
    w = cfg.tasks[task_name].get("wrist")
    obs = cfg.tasks[task_name].get("obstacles")          # T9: obstacles that exist only for this task
    tilt = cfg.tasks[task_name].get("tool_tilt")         # T11: this task's own tool lean per arm ([rx, ry, rz] or auto)
    e = cfg.tasks[task_name].get("instrument_e")         # 2026-12-12: this task's own yaw-to-tip length per arm (mm): the knife
    #                                                      tip measured by touch at the task's bent wrist pose (T5 / T13)
    tte = cfg.tasks[task_name].get("tool_tip_error")
    if not w and not obs and not tilt and not e and not cfg.tasks[task_name].get("tip_touch_offset") and tte is None:
        return cfg
    c = copy.deepcopy(cfg)
    for arm, mm in (e or {}).items():
        c.arms[arm].instrument_e = float(mm)
    if tte is not None:
        c.monitors.tool_tip_error = float(tte)
    for arm, d in (cfg.tasks[task_name].get("tip_touch_offset") or {}).items():   # measured (real - model) tip, world mm
        c.arms[arm].tip_touch_offset = [float(v) for v in d]
    for arm, deg in (w or {}).items():
        c.arms[arm].held_wrist_deg = [float(v) for v in deg]
    if obs:
        c.task.obstacles = copy.deepcopy(obs)
    for arm, deg in (tilt or {}).items():
        if deg == "auto":                                 # the planner picks it, once, before the cut (lean.py)
            from . import lean
            deg, _ = lean.choose(c, task_name, arm)
        c.arms[arm].tool_tilt_deg = [float(v) for v in deg]
    return c


def tip_error(cfg, arm):
    """Tip-error allowance (mm) for an arm: the CAD allowance until its TCP is verified on the robot."""
    return cfg["tip_error"]["verified" if cfg["arms"][arm]["tcp_status"] == "verified" else "cad"]


def stopping_distance(v, tau, b):
    """Distance covered after a slow-down command at speed v: delay, then constant deceleration."""
    return v * tau + v * v / (2.0 * b)


def derived(cfg, arm):
    """Inflation terms and zone sizes for one arm (mm); formulas as in rob8501 (README block 1)."""
    z, dt, eta = cfg.speed_zones, cfg.timing.delta, cfg.grid.eta_x
    base = tip_error(cfg, arm) + cfg.errors.camera_pose + eta
    out = Node()
    out.obstacle = float(cfg.monitors.get("obstacle_min_distance", 0.0))   # user 2026-12-20: the tip >= 10 mm off obstacles
    out.inflation = base + z.free * dt + out.obstacle       # keep-outs: anywhere in the cell + one step at free speed
    out.inflation_depth = base + z.sponge * dt              # depth limit: only the sponge speed is allowed there
    touch = (cfg.errors.get("depth_touch") or {}).get(arm)
    if touch is not None:                                   # tip height AT the sponge measured by touching it (touch
        out.inflation_depth = float(touch) + eta + z.sponge * dt   # check): replaces the tip and sponge-pose terms
    out.inflation_up = out.inflation_depth + out.obstacle   # obstacles grown upward by the height error only (load cells
                                                            # under the sponge, the wax stand), + the obstacle distance
    out.slow_zone_height = out.inflation + stopping_distance(z.free, cfg.timing.tau, cfg.model.b_decel)
    out.sponge_zone_margin = stopping_distance(z.slow, cfg.timing.tau, cfg.model.b_decel)
    out.usable_depth = cfg.task.sponge.d_max - out.inflation_depth
    return out


def tbd_entries(path=CONFIG_PATH):
    """Every config line marked '# TBD', with its dotted key path."""
    stack, out = [], []
    for number, line in enumerate(Path(path).read_text(encoding="utf-8").splitlines(), 1):
        match = re.match(r"^(\s*)([\w]+):", line)
        if not match:
            continue
        indent = len(match.group(1))
        while stack and stack[-1][0] >= indent:
            stack.pop()
        stack.append((indent, match.group(2)))
        if "# TBD" in line:
            out.append((number, ".".join(k for _, k in stack), line.strip()))
    return out


def validate(cfg):
    """Configuration errors that must stop synthesis (raises ValueError listing all of them)."""
    sp = cfg.task.sponge
    problems = []
    sm = (cfg.get("filter") or {}).get("smoothing") or {}
    if float(sm.get("max_dev", 0.0)) > float(cfg.model.w_max) / 2.0 + 1e-9:
        problems.append(f"filter.smoothing.max_dev {sm.get('max_dev')} mm/s > w_max / 2 = {cfg.model.w_max / 2:g}: "
                        "the streamed velocity must stay well inside the certificate's execution error")
    if sp.d_max >= sp.thickness - 3.0:
        problems.append(f"d_max {sp.d_max} mm >= sponge thickness {sp.thickness} mm - 3 mm: the tip could reach "
                        "the load cells under the sponge")
    if problems:
        raise ValueError("invalid configuration:\n  " + "\n  ".join(problems))
    return depth_notes(cfg)


def depth_notes(cfg):
    """Arms without a certified cutting depth (d_max <= depth inflation). Not a safety error: the inflated depth
    limit then reaches above the sponge top, so that tip cannot enter the sponge at all (the swap never does);
    task b (cutting) is impossible for it. Warned, not raised (2026-11-13: 20 mm sponge)."""
    sp = cfg.task.sponge
    return [f"{arm}: d_max {sp.d_max:g} mm <= depth inflation {derived(cfg, arm).inflation_depth:g} mm: no certified "
            "cutting depth (the tip cannot enter the sponge)" for arm in ("right", "left")
            if derived(cfg, arm).usable_depth <= 0]

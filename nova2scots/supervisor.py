"""
Supervisor state machine (one per arm; two-arm monitors feed both).

    NOMINAL         teleop -> SCOTS filter -> robot
    DEGRADED        in the slow zone (SCOTS caps apply) or a DEGRADED monitor failed (camera stale,
                    tracking residual): the filter is also capped at speed_zones.degraded_cap
    BACKUP_RETRACT  a BACKUP monitor failed: retract along +z (certified inputs only), then hold
    BACKUP_HOLD     a HOLD monitor failed, or the retract finished: stop (the Dobot holds position)
    RECOVERY        all monitors fine for recovery_dwell and force near zero: waits for a NEW
                    operator command, then NOMINAL / DEGRADED

A BACKUP failure goes straight from NOMINAL to BACKUP_RETRACT. A sponge drift additionally
latches `resynthesis_required`, which blocks recovery until a new controller is loaded.

Copied from rob8501_safe_teleop/safe_teleop/supervisor.py (this group, 2026-11) unchanged.
"""

from dataclasses import dataclass, field
from enum import Enum

from .monitors import Response


class Mode(Enum):
    NOMINAL = "NOMINAL"
    DEGRADED = "DEGRADED"
    BACKUP_RETRACT = "BACKUP_RETRACT"
    BACKUP_HOLD = "BACKUP_HOLD"
    RECOVERY = "RECOVERY"


BACKUP_MODES = (Mode.BACKUP_RETRACT, Mode.BACKUP_HOLD)


@dataclass
class Decision:
    mode: Mode
    cap: float | None             # extra speed cap for the filter (mm/s), None = SCOTS caps only
    reasons: list = field(default_factory=list)


class Supervisor:
    def __init__(self, cfg, name=""):
        self.cfg, self.name = cfg, name
        self.mode = Mode.NOMINAL
        self.resynthesis_required = False
        self.ok_since = None
        self.recovery_seq = None
        self.transitions = []     # (time, from, to, reason)

    def _go(self, now, mode, reason):
        if mode != self.mode:
            self.transitions.append((now, self.mode.value, mode.value, reason))
            self.mode = mode
            if mode in BACKUP_MODES:
                self.ok_since = None

    def clear_resynthesis(self):
        """Call after a new controller for the current sponge estimate has been loaded."""
        self.resynthesis_required = False

    def update(self, now, results, teleop_seq, in_slow_zone=False, retract_done=False):
        failed = [r for r in results if not r.ok]
        worst = max((r.response for r in failed), default=Response.NONE)
        reason = ", ".join(f"{r.name}{' (' + r.note + ')' if r.note else ''}" for r in failed
                           if r.response == worst) if failed else ""
        if any("resynthesis" in r.note for r in failed):
            self.resynthesis_required = True
        force = next((r for r in results if r.name == "force"), None)
        force_released = force is None or not (force.value == force.value) or force.value < self.cfg.monitors.force_release

        if worst == Response.BACKUP:
            if self.mode not in BACKUP_MODES:
                self._go(now, Mode.BACKUP_RETRACT, reason)
        elif worst == Response.HOLD:
            self._go(now, Mode.BACKUP_HOLD, reason)
        if self.mode == Mode.BACKUP_RETRACT and retract_done:
            self._go(now, Mode.BACKUP_HOLD, "retract finished")

        if self.mode == Mode.BACKUP_HOLD:
            clear = worst < Response.HOLD and force_released and not self.resynthesis_required
            if clear:
                self.ok_since = now if self.ok_since is None else self.ok_since
                if now - self.ok_since >= self.cfg.monitors.recovery_dwell:
                    self.recovery_seq = teleop_seq
                    self._go(now, Mode.RECOVERY, "monitors clear")
            else:
                self.ok_since = None
        elif self.mode == Mode.RECOVERY:
            if teleop_seq is not None and self.recovery_seq is not None and teleop_seq > self.recovery_seq:
                self._go(now, Mode.NOMINAL, "new operator command")
        if self.mode in (Mode.NOMINAL, Mode.DEGRADED):
            if worst == Response.DEGRADED or in_slow_zone:
                why = reason if worst == Response.DEGRADED else "slow zone"
                if self.mode != Mode.DEGRADED:
                    self._go(now, Mode.DEGRADED, why)
            elif self.mode == Mode.DEGRADED:
                self._go(now, Mode.NOMINAL, "clear")
        cap = self.cfg.speed_zones.degraded_cap if worst == Response.DEGRADED else None
        return Decision(self.mode, cap, [r.name for r in failed])

"""
A wrist turn in the middle of an online run (2026-12-31, tube_cut_free_end, user: "the knife should be horizontal and
below the tube in the last section"; "just allow it to change orientation halfway through the scots run, make it
work").

tasks.<t>.turn = {arm, at: [x, y, z], blade: {x4, z4, nominal}, deg_s}: the task runs in two PHASES on one stream.
  phase 1  the arm's wrist straight (the setup as it is): its route up to `at` (the task's routes, task.phase = 1)
  turn     both arms hold (the SCOTS move 0, certified at both tips); the arm's tip stays at `at` while its tip frame
           turns from the straight wrist's to the held blade (rcm.arms.<arm>.blade = turn.blade), slerped, its wrist
           at most turn.deg_s fast. Every step of the way has an rcm solution inside the wrist limits (checked here
           before the run); the shaft keeps passing through the port (rcm.Pivot.ik with the blade between)
  phase 2  the arm holds the blade (the setup with rcm.arms.<arm>.blade): its own SCOTS safety controller, reach
           tables, tool shapes and relative controller, from `at` (task.phase = 2)
Each phase is planned (and its tables built) as its own task by the joint SCOTS planner (nova2scots/online.py); the
runtime's SCOTS filter takes the phase-2 safety controller of the arm when the turn ends.
"""

import copy

import numpy as np

from .geometry import arm_offset


def phase_configs(cfg, task_name):
    """(arm, cfg of phase 1, cfg of phase 2): the task's section with phase = 1 / 2 and the phase's own start / goal."""
    t = cfg.tasks[task_name]
    tr = t.turn
    arm = str(tr.get("arm", "right"))
    other = "left" if arm == "right" else "right"
    at = [float(v) for v in tr.at]
    other_at = [float(v) for v in (tr.get("other_at") or t.grasp.point)]
    c1, c2 = copy.deepcopy(cfg), copy.deepcopy(cfg)
    t1, t2 = c1.tasks[task_name], c2.tasks[task_name]
    t1["phase"], t1[f"goal_{arm}"], t1[f"goal_{other}"] = 1, at, other_at
    t2["phase"], t2[f"start_{arm}"], t2[f"start_{other}"] = 2, at, other_at
    c2.rcm.arms[arm]["blade"] = copy.deepcopy(tr.blade)
    return arm, c1, c2


class Turn:
    """The turn between the phases: its orientations (planning frame) and length in SCOTS steps."""

    def __init__(self, cfg1, cfg2, task_name, arm, log=print):
        from scipy.spatial.transform import Rotation, Slerp
        from . import rcm
        from .arm import Arm
        from .vendor import kinematics as kin
        tr = cfg1.tasks[task_name].turn
        self.arm, self.dt = arm, float(cfg1.timing.delta)
        A1, A2 = Arm(cfg1, arm), Arm(cfg2, arm)
        off = arm_offset(cfg1, arm)
        self.at = np.asarray(tr.at, float)
        near = A1.pivot.seed_near(self.at + off)
        q = A1.ik(self.at + off, A1.q_start if near is None else near)
        if q is None:
            raise RuntimeError(f"turn: no straight-wrist pose of the {arm} tip at {self.at.tolist()}")
        R0 = A1.R_yaw @ (kin.flange_pose(q) @ A1.T_tcp(np.zeros(3)))[:3, :3]       # the straight wrist's tip frame
        R1 = np.asarray(A2.pivot.blade_fixed, float)                                # the held blade's
        self.slerp = Slerp([0.0, 1.0], Rotation.from_matrix(np.stack([R0, R1])))
        th, worst = [], 0.0
        try:                                 # every orientation of the way: an rcm pose inside the wrist limits
            for s in np.linspace(0.0, 1.0, 61):
                rcm.set_blade(arm, self.R(s))
                st = A2.pivot.straight_tip(self.at + off)
                if st is None:
                    raise RuntimeError(f"turn: no rcm pose inside the wrist limits at {100 * s:.0f} % of the {arm} "
                                       f"wrist's turn at {self.at.tolist()}")
                th.append(np.degrees(st[1]))
        finally:
            rcm.clear_blade(arm)
        th = np.array(th)
        if np.abs(th[0]).max() > 0.5:
            raise RuntimeError(f"turn: the straight wrist's frame gives wrist angles {th[0].round(2).tolist()} deg (not 0)")
        worst = float(np.abs(np.diff(th, axis=0)).sum(0).max())                     # deg the most-moving wrist joint turns
        self.steps = max(1, int(np.ceil(worst / float(tr.get("deg_s", 15.0)) / self.dt)))
        self.wrist_end_deg = th[-1].round(1).tolist()
        log(f"  turn: the {arm} wrist turns at {self.at.tolist()} from straight to {self.wrist_end_deg} deg "
            f"({worst:.0f} deg on its most-moving joint) in {self.steps * self.dt:.1f} s")

    def R(self, s):
        return self.slerp(float(np.clip(s, 0.0, 1.0))).as_matrix()

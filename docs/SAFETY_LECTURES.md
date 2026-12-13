# Safety in the Nova 2 + da Vinci system, mapped to ROB8501 Lectures 16 and 17

Two Dobot Nova 2 arms (right: knife, left: gripper) share a sponge workspace. Every motion command, planned or
operator-driven, passes through a SCOTS safety controller and a runtime supervisor before it reaches an arm.
This note shows where each idea from Lecture 16 (safe autonomy architectures) and Lecture 17 (planning under
uncertainty) appears in the code, what we added for this report, and what is still missing.

## 1. Lecture 16: where each idea is implemented

| Lecture 16 | In this system | Code |
|---|---|---|
| Combined architecture: a safety filter in normal operation, a backup on faults (slides 5, 8) | The SCOTS filter replaces each requested tip velocity with the nearest certified one. A supervisor per arm switches to a backup when a monitor fails. | `safety_filter.py`, `supervisor.py`, `runtime.py` |
| The supervisor has real command authority ("who may send a command?") | One command path to the arms (`robot_io.HardwareRobot`). A real run is refused while another program (the `nova2` GUI, teleop) is driving the arms. It needs the `--hardware` flag and a typed confirmation phrase. | `robot_io.py`, `hardware.other_programs` |
| Certified held inputs U_cert: safe over the whole interval, recoverable at its end (slides 17, 34) | The SCOTS safety game on a 2.5 mm grid, solved with pFaces. An input u is allowed in a cell only if every successor under the disturbance bound w ≤ w_max stays outside the inflated keep-outs and inside the winning domain, so a safe input always remains. The filter is the argmin of ‖u − u_N‖ over that set. | `synthesis.py`, `controller.py` |
| Recovery state machine (slide 31) | NOMINAL → DEGRADED (speed capped at 10 mm/s) → BACKUP_HOLD / BACKUP_RETRACT → RECOVERY (0.5 s with every monitor clear, then a new command) → NOMINAL | `supervisor.py` |
| A fallback suited to the task (slide 30) | Hold (the Nova 2 holds its pose); retract upward with certified inputs only, never toward the sponge; a separation retreat that moves the two tips apart | `runtime.py` |
| Stopping budget d_req = r + vτ + v²/(2b) (slides 20–24) | Slow-zone height = inflation + vτ + v²/(2b) = 18.5 + 30·0.2 + 30²/200 = 29 mm. The tool-separation threshold also adds the braking distance at the closing speed. | `config.derived`, `monitors.prediction_margin` |
| Detection is not instant braking: budget the delay τ | The monitors check delay-predicted tips (p̂ = p + τ·u, the motion still in flight). The plan follower aims τ ahead. | `monitors.Predictor`, `plan.PlanOperator` |
| Robust clearance ‖p̂ − ô‖ ≥ R_sep + ε_p + ε_o (slide 45) | Nearest surfaces of the two tools ≥ 4 + 8 + 8 = 20 mm (R_sep plus the tip error of each instrument). Shafts and instrument housings ≥ 7 mm surface distance from each other, the pole, the camera and the plate. Both grow by the prediction and braking terms. | `monitors.tip_separation`, `monitors.shafts` |
| Residual monitor ρ = x̂ₖ₊₁ − x̂ₖ₊₁\|ₖ (slides 42–44) | `residual`: measured minus predicted tip motion > 6 mm → DEGRADED | `monitors.residual` |
| Monitor the assumptions; each alarm has a response (slides 40, 46) | 13 monitors, each with a threshold and a fixed response (section 2) | `monitors.py` |
| Correct history: record the action actually applied (L17 slide 25) | The predictor records the command actually streamed, after the filter, not the requested one | `runtime.tick` |
| Test the boundaries (slide 55) | Fault injection: an unsafe command, stale feedback, an arm tracking at 25 %, a missed deadline, both arms driven at each other, and (new) a stuck arm. The fault table records the reaction time and the final state. | `faults.py`, `results/sim/fault_table.md` |
| Measure both sides (slide 39) | Each run records the minimum margins, late ticks, task time, tracking error, the share of commands the filter changed, the time in each mode, and every transition | `simrun.evaluate` |
| From proof to hardware (slide 51) | Math: the SCOTS certificate. Numerics: pFaces checked cell-for-cell against a numpy solver. Software: fake Nova 2 controllers in real time, plus a rehearsal of the real-arm path. Hardware: the real runs. | `tests/`, `results/hardware/` |

## 2. Assumption ledger (Lecture 16, slides 49–50)

The guarantee is conditional: **if** every assumption below holds and the supervisor enforces the filter, **then**
every tip stays out of every inflated keep-out and the tips and shafts stay apart. Each row gives the assumption,
the evidence for it, the monitor that watches it at runtime, and what happens if it fails.

| Assumption | Value | Evidence | Monitor at runtime | If it fails |
|---|---|---|---|---|
| Tip position error | ≤ 8 mm per tip (CAD; 3 mm once measured) | PDF kinematics; with straight wrists the two arms' corner touches agree within 3–5 mm. With the knife wrist bent for T5 the modelled tip stood 9.7 and 10.6 mm from the real one, so each task with a bent wrist carries a measured offset (`tip_touch_offset`) | — (static) | Inflation and the 20 mm tool limit are too small: touch a known corner in the wrist pose of the task (`touch_check.py`) and set the offset or raise `tip_error` |
| Tip height error at the sponge | knife ≤ 4 mm, gripper ≤ 7.5 mm | touch checks on the sponge top with each instrument | — | The depth limit may be crossed: redo the touch check |
| Execution error per step | ‖w‖ ≤ 8 mm/s | the fake controllers and the real runs track within 1–5 mm | `residual` > 6 mm → DEGRADED | The certificate no longer covers the motion: slow down (DEGRADED) |
| Command delay | τ ≤ 0.2 s | 50 Hz stream, measured reply times | `freshness` (deadline 15 ms) → HOLD | The stopping budget is too small: hold |
| Braking | b ≥ 100 mm/s² | model value (rob8501); the runs' tracking (1–5 mm) is consistent with it, not a measured deceleration | `residual`, `schedule` | Recompute the slow zones with a smaller b |
| State estimate is fresh | robot feedback ≤ 0.05 s; wrist read-back ≤ 0.35 s | the Nova 2 feedback stream (port 30004); the instrument nodes' joint_states | `feedback`, `wrist_age` → HOLD | Act on a stale state: hold |
| Wrist pose as modelled | within 3° of the held pose (straight, or the bent pose of the task) | `wrist_pose.py` photos; the read-back is verified before a run | `wrist` → DEGRADED; a run refuses to start if any wrist is > 3° off | The tip moves up to ~35 mm: refuse / slow down |
| Arms are where we think (base registration) | registered once, by touching common points | `teach_points.py` frame fit | `schedule` deviation | Re-register |
| Sponge pose | centre ±2 mm, top ±1.5 mm (after corner touches) | corner touches with both arms | `camera` drift (not yet connected); the L17 belief (section 4) | Cuts miss the boundary (task failure, not a collision): re-touch |
| The supervisor runs | every 20 ms | real-time loop, garbage collector paused | `freshness` deadline | **Shared compute stall** (section 5) |
| Nothing else commands the arms | — | checked before every real run | `robot_status` → HOLD | Refuse to start |

## 3. New: the progress (stuck) monitor (Lecture 16, slide 38)

"A filter can keep a robot stuck." Before this change, a permanent hold, for example two tips waiting for each
other, would wait forever. Now:

- **Monitor 13, `progress`:** the shared plan clock has not advanced for `monitors.stuck_max_s` = 20 s (longer than any handled
  fault keeps the clock stopped: the unsafe-command scenario holds it about 10 s and then recovers) while the
  task is unfinished. A deliberate operator hold does not count.
- **Response:** BACKUP for both arms. Each retracts upward with certified inputs, then holds, and the run **ends**
  with "stuck" in the summary. The task is revised (ended), not waited out.
- **Test:** `tests/test_faults.py::test_stuck_task_retracts_holds_and_ends`. The gripper executes 0 % of its
  commands for 24 s. The clock stops, "stuck" is declared after 20 s, both arms retract and hold, the tips never
  come closer than the limit, and the run ends.

## 4. Lecture 17 on this rig: the sponge belief and the touch-scan decision

The sponge's true pose is a hidden state. The tasks are planned on an estimate. In an early session the
tape-measured estimate was 20 mm and 39 mm off, the gripper pressed beside the sponge, and the corner touches (a
sensing action) fixed it. `nova2scots/belief.py` makes that decision explicit, in the form of the lecture's doorway example:

- **Belief:** a Gaussian per axis (x, y, top z) for the error of the estimate. It is stored in
  `results/sponge_belief.json` and updated:
  - **predict** (slide 14): a known slide of the sponge by hand (8 mm) moves the mean and adds σ_move = 2 mm;
    `scan_decision.py --moved` adds the uncertainty of an unmeasured handling;
  - **correct** (slide 15): each corner-touch session, `touch_check.py --corners`, applies a per-axis Bayes
    (Kalman) update.
- **States:** A (aligned: every axis within the task tolerance, 8 / 8 / 2 mm) and M (misaligned).
  b(A) = Πᵢ Pr(|eᵢ| ≤ tolᵢ).
- **Actions and rewards:**
  - Cut: 0 if A, −10 if M (a spoiled sponge and a redo);
  - Scan: −1 (corner touches, about 1–2 min), then Cut on the corrected estimate.
- **Bellman comparison** (slides 22–23):
  - Q(Cut) = (1 − b(A))·(−10);
  - Q(Scan) = −1 + (1 − b′(A))·(−10), where b′ is the belief after the touch update;
  - choose the larger. The value of information is Q(Scan) − Q(Cut).

`scripts/scan_decision.py --what-if` on our numbers:

| Belief | σ x / y / z (mm) | b(A) now | b(A) after a scan | Q(Cut) | Q(Scan) | Decision |
|---|---|---|---|---|---|---|
| tape measure only | 10 / 10 / 3 | 0.16 | 0.77 | −8.36 | −3.30 | **scan** |
| after a slide by hand (8 mm) | 3.2 / 2.8 / 2.1 | 0.66 | 0.84 | −3.43 | −2.64 | **scan** |
| after both arms' corner touches (now) | 1.8 / 1.4 / 1.4 | 0.85 | 0.92 | −1.53 | −1.81 | **cut** |

The tape-measured case is the one that cost us a failed run on the real arms. `scripts/scan_decision.py` prints
the decision; run it before a session that probes or cuts. As slide 25 says, it is advice about expected
return. It never changes what the safety layer allows.

## 5. Not yet covered (open)

- **Shared compute stall (L16 slide 53).** The monitors run in the same process as the plan follower. If that
  process freezes, nothing new is streamed and we rely on the Nova 2 stopping when its ServoJ stream stops. An
  independent watchdog process that sends a stop on a missing heartbeat would close this gap.
- **Leaving the operating domain (slide 52).** The sponge-drift monitor exists but the camera is not connected, so
  the operator has to signal a moved sponge. With the camera, a moved sponge would trigger BACKUP and a belief
  correction automatically.
- **Support in the cut of T12.** The knife enters the sponge only after the gripper presses because the plan orders
  it so (rendezvous tags) and a hold of either arm stops the shared plan clock for both. No monitor checks at run
  time that the gripper is on the sponge, and contact is not sensed.
- **Monitors cannot establish everything (slide 48).** The ledger values (tip error, w_max, b) come from finite
  measurements; passing runs are evidence within the tested conditions, not proof outside them.

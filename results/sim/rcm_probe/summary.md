# Simulation: task rcm_probe (2026-12-23 21:37)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right synthesized (pfaces); left cache (pfaces); plan: planned (sequence (rcm_knife forward, rcm_knife back, rcm_gripper forward, rcm_gripper back; certified by plan.check)).
- **Task time: 32.52 s** (both tips settled within 2.2 mm of the plan's end); plan 32.8 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.8 mm, left 0.4 mm (to the task goal: right 0.8 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 1.9 mm, left 2.3 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.637 mm at most (specification <= 5 mm).

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 29.8 s, both arms moving 0.0 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 35.8 | 20 |
| tip - tip (centres) | 45.6 | 28 |
| shaft - shaft (surface) | 35.9 | 7 |
| shaft - camera pole | 21.3 | 10 |
| shaft - camera | 43.5 | 10 |
| instrument housing, nearest (right housing-camera) | 31.7 | 10 |
| shaft - obstacle (pencil) | 26.9 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 221.9 | 221.6 |
| camera | 301.6 | 302.5 |
| plate | 32.0 | 30.9 |
| depth limit | 22.0 | 20.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 12.0 % of the nominal commands.
- ServoJ commands streamed: 3582; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.

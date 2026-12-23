# Simulation: task rcm_probe (2026-12-24 02:53)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right synthesized (pfaces); left cache (pfaces); plan: planned (sequence (rcm_knife forward, rcm_knife back, rcm_gripper forward, rcm_gripper back; certified by plan.check)).
- **Task time: 36.54 s** (both tips settled within 1.1 mm of the plan's end); plan 36.6 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.1 mm, left 0.5 mm (to the task goal: right 0.1 / left 0.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.2 mm, left 2.3 mm.

- Shaft offset sideways at the pivot (rcm): right 1.788 mm, left 1.637 mm at most (specification <= 5 mm).

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 33.6 s, both arms moving 0.0 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 39.3 | 20 |
| tip - tip (centres) | 48.2 | 28 |
| shaft - shaft (surface) | 39.3 | 7 |
| shaft - camera pole | 22.2 | 10 |
| shaft - camera | 42.7 | 10 |
| instrument housing, nearest (right housing-camera) | 28.0 | 10 |
| shaft - obstacle (pencil) | 27.3 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 220.8 | 221.0 |
| camera | 302.3 | 302.7 |
| plate | 31.3 | 31.4 |
| depth limit | 21.3 | 21.4 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 5.8 % of the nominal commands.
- ServoJ commands streamed: 3962; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.

# Simulation: task rcm_probe (2026-12-22 20:25)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (sequence (rcm_knife forward, rcm_knife back, rcm_gripper forward, rcm_gripper back; certified by plan.check)).
- **Task time: 13.82 s** (both tips settled within 4.3 mm of the plan's end); plan 14.4 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 1.4 mm (to the task goal: right 1.3 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.4 mm, left 4.2 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.379 mm at most (specification <= 5 mm).

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 11.4 s, both arms moving 0.0 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 36.0 | 20 |
| tip - tip (centres) | 46.0 | 28 |
| shaft - shaft (surface) | 35.8 | 7 |
| shaft - camera pole | 22.0 | 10 |
| shaft - camera | 35.5 | 10 |
| instrument housing, nearest (right housing-camera) | 21.3 | 10 |
| shaft - obstacle (pencil) | 25.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 222.0 | 220.5 |
| camera | 299.7 | 300.9 |
| plate | 29.7 | 31.5 |
| depth limit | 19.7 | 21.5 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 8.0 % of the nominal commands.
- ServoJ commands streamed: 1744; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.

# Simulation: task rcm_probe (2026-12-23 14:41)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (sequence (rcm_knife forward, rcm_knife back, rcm_gripper forward, rcm_gripper back; certified by plan.check)).
- **Task time: 13.18 s** (both tips settled within 4.3 mm of the plan's end); plan 13.8 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.5 mm, left 1.3 mm (to the task goal: right 0.5 / left 1.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.5 mm, left 3.8 mm.

- Shaft offset sideways at the pivot (rcm): right 1.48 mm, left 1.379 mm at most (specification <= 5 mm).

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 10.8 s, both arms moving 0.0 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 35.3 | 20 |
| tip - tip (centres) | 44.6 | 28 |
| shaft - shaft (surface) | 35.2 | 7 |
| shaft - camera pole | 21.8 | 10 |
| shaft - camera | 45.5 | 10 |
| instrument housing, nearest (right housing-camera) | 32.0 | 10 |
| shaft - obstacle (pencil) | 26.9 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 222.2 | 222.5 |
| camera | 298.5 | 303.2 |
| plate | 31.6 | 30.9 |
| depth limit | 21.6 | 20.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 10.1 % of the nominal commands.
- ServoJ commands streamed: 1684; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
